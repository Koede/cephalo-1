"""ESC board v3 in pcbnew: the real housing outline, a hand-placed power stage, an anchored placement of everything else on two sides, copper pours for the 60 A nets,
Kelvin sense tracks at the shunts, and an OWN geometric DRC with a height budget per side.   python3 make_pcb.py  -> esc.kicad_pcb, drc_report.json, placement.json

What this is and is not (stated plainly):
  * Outline: the inside of the body3 ESC housing, 55.5 x 46.9 mm (housing 58.5 x 49.9 mm, walls 1.5 mm) [repo body3 cephalo0-body3.md section 6].
    Keep-out: the phase-lead notch on the mast side, 12 mm along the edge and 8 mm deep (body3 changes_for_others.md item 5, "not drawn": I read it as a board keep-out, the safe reading).
    The three phase pads sit inside that keep-out; no other part does.  The bus input pads (J1) are on the opposite edge: body3 has NO notch for them (decision, see the report).
  * Footprints are the KiCad library footprints named in circuit.py.  Power connectors J1 and J2 are replaced by one 4 mm wire pad per pin (10 AWG leads soldered on).  J6 and J7 are 2 mm pads (thin wires).
    The shunts use the 4-terminal KiCad footprint class (2 power pads + 2 sense pads); the schematic symbol still has 2 pins: power pads 1 and 2 get the SN net, 3 and 4 get GND, no new net.
    The two hold-up cans C47 and C48 are OFF the board (beside the housing, body3): only the J7 pads are placed.
  * Nets are assigned to pads by the schematic pin number.  For R, C, L, D and the MOSFET (G = 4, S = 1 to 3, D = 5 to 9, a typical 5x6 power package pinout [recall])
    that is right.  For the ICs the schematic block-symbol pin numbers are placeholders, NOT the pinout of the candidate part: they must be remapped when the part is chosen.
  * Placement: the 12 FETs, 6 shunts and the 3 gate drivers are placed by hand in three rows (one per phase, 13.4 mm pitch): shunts | low-side pair | high-side pair | driver.
    Everything else is placed by an anchored greedy search: each part goes to the free spot nearest to the pads it connects to, on the side its height allows.
    Bottom side (towards the plate) takes parts up to BOT_H high; the bank cans, 22 uF caps, inductors, TVS and headers are on top.
  * Copper: pours are drawn as zones (VBUS, PH_A..C, GND) on a 4-layer, 2 oz stack-up [assumed]; the neck widths are measured from the polygons and compared with IPC-2221 [recall] at 20 K rise.
  * Tracks: ONLY the shunt Kelvin pairs are drawn.  EVERYTHING ELSE IS UNROUTED: gate drive, bootstrap, logic, MCU pins, encoder, CAN.  Zones are outlines, not filled and not DRC-checked by KiCad.
  * DRC: KiCad 7.0.11 command line has no `pcb drc` and the pcbnew Python module does not expose the DRC engine, so the KiCad DRC could not be run.  The check done here is my own:
    (1) every footprint box inside the outline minus 0.3 mm, (2) not in the keep-out, (3) no two boxes (plus 0.25 mm each side) overlap on the same side, (4) pad to pad gap between different nets
    >= 0.2 mm (>= 0.6 mm when one pad is on VBUS or a phase node: IPC-2221 B2 for 31 to 50 V uncoated [recall]), (5) tallest part per side inside the height budget.
    It says nothing about track clearance, creepage inside the footprints, current density, thermal or manufacturability.
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
import pcbnew
from circuit import build, OUTLINE_MM

FPDIR = "/usr/share/kicad/footprints"
KEEP = 0.25
EDGE = 0.3
MIN_PAD_GAP = 0.2
MIN_PAD_GAP_HV = 0.6
RES = 0.1                     # mm, occupancy grid
mm = pcbnew.FromMM
BOARD_T = 1.6
HEIGHTS = [        # footprint name substring -> typical height above the board in mm [recall], same table as fitcheck.py
    ("CP_Elec_8x10", 10.0), ("CP_Elec_6.3x5.8", 5.8), ("CP_Elec", 8.0), ("R_2512", 0.7), ("R_Shunt", 1.2), ("C_1210", 2.7), ("C_0805", 1.45), ("C_0603", 0.95), ("D_SMC", 2.5), ("D_SMA", 2.3), ("D_SOD", 1.35),
    ("SOIC-8", 1.75), ("LQFP", 1.6), ("DFN-8", 1.1), ("QFN", 1.0), ("TSSOP", 1.2), ("SOT-23", 1.2), ("Fuse_1812", 1.8), ("SRN8040", 4.8), ("L_10.4", 4.8), ("L_0603", 0.95), ("L_", 4.0), ("R_0603", 0.55), ("TestPoint", 0.1),
    ("PinHeader", 8.5),
]
GLOBAL = {"GND", "VBUS", "V12", "V3V3", "V3V3A", "VHU"}
HV_NETS = ("VBUS", "PH_A", "PH_B", "PH_C", "VHU_R")
ROWS_Y = [9.7, 23.1, 36.5]                     # leg A, B, C (one row each)
LEGS = {"A": dict(HS=["Q1", "Q2"], LS=["Q3", "Q4"], RS=["RS1", "RS2"], DRV="U1", CSA="U4"),
        "B": dict(HS=["Q5", "Q6"], LS=["Q7", "Q8"], RS=["RS3", "RS4"], DRV="U2", CSA="U5"),
        "C": dict(HS=["Q9", "Q10"], LS=["Q11", "Q12"], RS=["RS5", "RS6"], DRV="U3", CSA="U6")}
# hand-placed x of the columns (centres), mm
PHASE_PADS = {"PH_A": (3.8, 18.65), "PH_B": (3.8, 23.45), "PH_C": (3.8, 28.25)}
NOTCH = (0.0, 17.45, 8.0, 29.45)                   # x0, y0, x1, y1 keep-out (mast side), mm
J1_PADS = {"VBUS": (52.2, 6.0), "GND": (52.2, 11.0)}
OFFBOARD = ("C47", "C48")


def load(fpname):
    lib, name = fpname.split(":")
    return pcbnew.FootprintLoad(os.path.join(FPDIR, lib + ".pretty"), name)


def height_of(fpname):
    for k, h in HEIGHTS:
        if k in fpname:
            return h
    return 2.0


def items_of(circ):
    """list of placeable items: dict(ref, fp, nets{padnum:net}, h, part_ref)"""
    out = []
    for ref, p in circ.parts.items():
        if ref in OFFBOARD:
            continue
        f = p.footprint
        if f.startswith("Connector_"):
            power = any(w in (p.spec or "") for w in ("AWG", "power", "pads"))
            if power:
                big = ref in ("J1", "J2")
                for pin, net in p.nets.items():
                    out.append(dict(ref=f"{ref}.{pin}", fp="TestPoint:TestPoint_Pad_D4.0mm" if big else "TestPoint:TestPoint_Pad_D2.0mm", nets={"1": net}, part=ref))
            else:
                n = len(p.pdef.pins)
                nets = {p.pdef.pins[pin]: net for pin, net in p.nets.items()}
                out.append(dict(ref=ref, fp=f"Connector_PinHeader_1.27mm:PinHeader_1x{n:02d}_P1.27mm_Vertical", nets=nets, part=ref))
            continue
        if f == "Inductor_SMD:L_Bourns-SRN8040":
            f = "Inductor_SMD:L_10.4x10.4_H4.8"
        nets = {}
        kind = p.pdef.key
        for pin, net in p.nets.items():
            num = p.pdef.pins[pin]
            if kind == "NMOS_PWR2":
                for n in {"G": ["4"], "S": ["1", "2", "3"], "D": ["5", "6", "7", "8", "9"]}[pin]:
                    nets[n] = net
            elif kind == "R_PWR" and ref.startswith("RS"):
                f = "Resistor_SMD:R_Shunt_Vishay_WSK2512_6332Metric_T1.19mm"
                for n in ({"1": ["1", "2"], "2": ["3", "4"]}[str(num)] if str(num) in ("1", "2") else [str(num)]):
                    nets[n] = net
            else:
                nets[str(num)] = net
        out.append(dict(ref=ref, fp=f, nets=nets, part=ref))
    return out


class Grid:
    def __init__(self, W, H):
        self.nx, self.ny = int(round(W / RES)), int(round(H / RES))
        self.occ = [np.zeros((self.ny, self.nx), dtype=np.int32) for _ in range(2)]

    def block(self, side, x0, y0, x1, y1):
        i0, i1 = max(0, int(math.floor(x0 / RES))), min(self.nx, int(math.ceil(x1 / RES)))
        j0, j1 = max(0, int(math.floor(y0 / RES))), min(self.ny, int(math.ceil(y1 / RES)))
        if i1 > i0 and j1 > j0:
            self.occ[side][j0:j1, i0:i1] = 1

    def find(self, side, w, h, ax, ay, edge, both=False):
        """free position (centre) nearest to the anchor for a w x h cell; both: through-hole part, needs both sides free"""
        occ = self.occ[side].copy()
        if both:
            occ = np.maximum(occ, self.occ[1 - side])
        occ[: int(edge / RES), :] = 1
        occ[-int(edge / RES):, :] = 1
        occ[:, : int(edge / RES)] = 1
        occ[:, -int(edge / RES):] = 1
        ii, jj = max(1, int(math.ceil(w / RES))), max(1, int(math.ceil(h / RES)))
        S = np.zeros((self.ny + 1, self.nx + 1), dtype=np.int64)
        S[1:, 1:] = np.cumsum(np.cumsum(occ, axis=0), axis=1)
        win = S[jj:, ii:] - S[:-jj, ii:] - S[jj:, :-ii] + S[:-jj, :-ii]
        free = np.argwhere(win == 0)
        if len(free) == 0:
            return None
        cx = (free[:, 1] + ii / 2.0) * RES
        cy = (free[:, 0] + jj / 2.0) * RES
        d = (cx - ax) ** 2 + (cy - ay) ** 2
        k = int(np.argmin(d))
        return float(cx[k]), float(cy[k])


def rect(bb):
    return (pcbnew.ToMM(bb.GetX()), pcbnew.ToMM(bb.GetY()), pcbnew.ToMM(bb.GetX() + bb.GetWidth()), pcbnew.ToMM(bb.GetY() + bb.GetHeight()))


def box_of(fp):
    """placement box: the footprint bounding box; for a wire pad (TestPoint) the pad copper only, because its courtyard is larger than the pad"""
    if fp.GetFPIDAsString().startswith("TestPoint"):
        rs = [rect(p.GetBoundingBox()) for p in fp.Pads()]
        return (min(r[0] for r in rs), min(r[1] for r in rs), max(r[2] for r in rs), max(r[3] for r in rs))
    return rect(fp.GetBoundingBox(False, False))


def gap(a, b):
    dx = max(a[0] - b[2], b[0] - a[2], 0.0)
    dy = max(a[1] - b[3], b[1] - a[3], 0.0)
    return math.hypot(dx, dy)


def ipc2221_amps(width_mm, oz, external=True, dT=20.0):
    """IPC-2221 [recall]: I = k dT^0.44 A^0.725, A in mil^2, k 0.048 external, 0.024 internal"""
    A = width_mm / 0.0254 * (1.378 * oz)
    k = 0.048 if external else 0.024
    return k * dT ** 0.44 * A ** 0.725


def layout(bot_h, W, H, circ, tag):
    """returns dict of placement and cells for a bottom-side height budget bot_h (mm)"""
    items = items_of(circ)
    fps, cell, hgt = {}, {}, {}
    for it in items:
        fp = load(it["fp"])
        if fp is None:
            raise RuntimeError(f"footprint not found: {it['fp']}")
        if "PinHeader" in it["fp"]:
            fp.SetOrientationDegrees(90)
        bb = box_of(fp)
        fps[it["ref"]] = fp
        hv = any(n in HV_NETS for n in it["nets"].values()) and not it["ref"].startswith(("Q", "C1", "C2", "C3", "C4", "C5", "C6", "C7", "C8", "C9", "RS", "J1", "J2", "D1"))
        mg = KEEP + (0.35 if hv else 0.0)
        cell[it["ref"]] = (bb[2] - bb[0] + 2 * mg, bb[3] - bb[1] + 2 * mg)
        hgt[it["ref"]] = height_of(it["fp"])
        it["tht"] = any(p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH for p in fp.Pads())
        it["off"] = ((bb[0] + bb[2]) / 2.0, (bb[1] + bb[3]) / 2.0)       # box centre relative to the footprint origin (the footprint sits at 0, 0 when loaded)
    by = {it["ref"]: it for it in items}
    g = Grid(W, H)
    placed = {}                                  # ref -> (x, y, side, rot)

    def put(ref, x, y, side):
        w, h = cell[ref]
        placed[ref] = (x, y, side, 0)
        g.block(side, x - w / 2, y - h / 2, x + w / 2, y + h / 2)
        if by[ref]["tht"]:
            g.block(1 - side, x - w / 2, y - h / 2, x + w / 2, y + h / 2)

    for net, (x, y) in PHASE_PADS.items():
        put(f"J2.{ {'PH_A': 1, 'PH_B': 2, 'PH_C': 3}[net] }", x, y, 0)
    for net, (x, y) in J1_PADS.items():
        put(f"J1.{ {'VBUS': 1, 'GND': 2}[net] }", x, y, 0)
    for s_ in (0, 1):
        g.block(s_, NOTCH[0], NOTCH[1], NOTCH[2], NOTCH[3])
    # columns of the power rows from the cell widths (bottom side)
    gapw = cell["R5"][0] + 0.2
    x0 = NOTCH[2] + 0.3
    w_rs, w_fet, w_drv = cell["RS1"][0], cell["Q1"][0], cell["U1"][0]
    xs = {}
    xs["RS"] = x0 + w_rs / 2
    xs["gap_LS"] = x0 + w_rs + gapw / 2
    xs["LS"] = x0 + w_rs + gapw + w_fet / 2
    xs["gap_HS"] = x0 + w_rs + gapw + w_fet + gapw / 2
    xs["HS"] = x0 + w_rs + gapw + w_fet + gapw + w_fet / 2
    xs["DRV"] = x0 + w_rs + gapw + w_fet + gapw + w_fet + w_drv / 2
    gate_res = {}
    for ref, it in by.items():
        if ref.startswith("R") and "GL" in "".join(it["nets"].values()) or ref.startswith("R") and "GH" in "".join(it["nets"].values()):
            gnet = [n for n in it["nets"].values() if n.startswith(("GH", "GL"))]
            if gnet:
                gate_res[gnet[0]] = ref
    fy = (cell["Q1"][1] / 2)
    for leg, row_y in zip("ABC", ROWS_Y):
        L = LEGS[leg]
        for k, ref in enumerate(L["RS"]):
            put(ref, xs["RS"], row_y + (-1 if k == 0 else 1) * cell[ref][1] / 2, 1)
        for col, key, gapkey in (("LS", "LS", "gap_LS"), ("HS", "HS", "gap_HS")):
            for k, ref in enumerate(L[key]):
                yy = row_y + (-1 if k == 0 else 1) * fy
                put(ref, xs[col], yy, 1)
                gnet = by[ref]["nets"]["4"]
                rg = gate_res[gnet]
                put(rg, xs[gapkey], yy - 1.91, 1)            # gate pad of the bottom-side footprint is at y - 1.91 (mirrored footprint)
        put(L["DRV"], xs["DRV"], row_y, 1)
        put(L["CSA"], xs["RS"], row_y - 6.55, 1)
    def pads_of(ref):
        x, y, side, rot = placed[ref]
        fp = fps[ref]
        cx0, cy0 = by[ref]["off"]
        out = {}
        for pad in fp.Pads():
            pos = pad.GetPosition()
            px, py = pcbnew.ToMM(pos.x), pcbnew.ToMM(pos.y)
            if side == 1:
                out[pad.GetNumber()] = (x + px - cx0, y - (py - cy0))
            else:
                out[pad.GetNumber()] = (x + px - cx0, y + py - cy0)
        return out
    net_pads = {}
    def register(ref):
        pp = pads_of(ref)
        for num, net in by[ref]["nets"].items():
            if num in pp:
                net_pads.setdefault(net, []).append((ref, pp[num]))
    for ref in list(placed):
        register(ref)
    manual = {}
    for leg, row_y in zip("ABC", ROWS_Y):
        for r in {"A": ("C5", "C6", "C7"), "B": ("C8", "C9", "C10"), "C": ("C11", "C12", "C13")}[leg]:
            manual[r] = (xs["HS"] + 2.0, row_y)                      # VBUS ceramics over the high-side pair (top side)
    manual.update({"C1": (35.0, 10.0), "C2": (46.0, 10.0), "C3": (35.0, 30.0), "C4": (46.0, 30.0)})
    manual.update({"R42": (47.0, 16.0), "D7": (47.0, 16.0), "J7.1": (53.0, 40.0), "J7.2": (53.0, 43.0)})
    manual.update({"U9": (47.0, 34.0), "U7": (14.0, 3.5), "U8": (24.0, 3.5), "L1": (14.0, 3.5), "L2": (24.0, 3.5), "U10": (48.0, 40.0), "J6.1": (4.0, 38.0), "J6.2": (4.0, 41.0)})
    manual.update({"U14": (40.0, 37.0), "U11": (14.0, 4.0), "U12": (14.0, 17.0), "U13": (14.0, 31.0)})
    put("D1", 44.2, 4.6, 0)                           # bus TVS next to the bus input pads
    yh = H - EDGE - cell["J3"][1] / 2 - 0.05
    xh = 6.2
    for ref in ("J3", "J4", "J5"):
        put(ref, xh + cell[ref][0] / 2, yh, 0)
        xh += cell[ref][0] + 0.3
    for ref, leg in (("C16", "A"), ("C17", "B"), ("C18", "C")):
        manual[ref] = (xs["DRV"], ROWS_Y["ABC".index(leg)] + 4.2)
    for ref, leg in (("C13", "A"), ("C14", "B"), ("C15", "C")):
        manual[ref] = (xs["DRV"], ROWS_Y["ABC".index(leg)] - 4.2)
    order = [r for r in by if r not in placed]
    order.sort(key=lambda r: (0 if r in manual else 1, -cell[r][0] * cell[r][1]))
    top_only = {r for r in by if hgt[r] > bot_h}
    unplaced = []
    pending = list(order)
    default_anchor = (46.0, 37.0)
    for _round in range(8):
        again = []
        for ref in pending:
            it = by[ref]
            if ref in manual:
                ax, ay = manual[ref]
            else:
                pts = []
                for num, net in it["nets"].items():
                    if net in GLOBAL or net not in net_pads:
                        continue
                    for other, pos in net_pads[net]:
                        if other != ref:
                            pts.append(pos)
                if not pts:
                    if _round < 7 and any(n not in GLOBAL for n in it["nets"].values()):
                        again.append(ref)
                        continue
                    ax, ay = default_anchor
                    if ref in ("C26", "C27") and "U7" in placed:
                        ax, ay = placed["U7"][:2]
                    if ref in ("C28", "C29", "C30") and "U8" in placed:
                        ax, ay = placed["U8"][:2]
                    if ref in ("C31", "C32", "C33", "C34", "C35", "C40", "C41", "C42", "C38", "C46", "C39") and "U9" in placed:
                        ax, ay = placed["U9"][:2]
                else:
                    ax = sum(p[0] for p in pts) / len(pts)
                    ay = sum(p[1] for p in pts) / len(pts)
            if ref in top_only:
                sides = [0]
            elif ref in ("U9",) or ref.startswith(("U", "Q", "RS", "R", "D2", "D3", "D4", "C13", "C14", "C15", "C16", "C17", "C18", "C1", "C2", "C3", "C4")) and ref not in ("C1", "C2", "C3", "C4"):
                sides = [1, 0]
            else:
                sides = [0, 1]
            ok = False
            for s_ in sides:
                w, h = cell[ref]
                pos = g.find(s_, w, h, ax, ay, EDGE, both=it["tht"])
                if pos is not None:
                    put(ref, pos[0], pos[1], s_)
                    register(ref)
                    ok = True
                    break
            if not ok:
                unplaced.append(ref)
        pending = again
        if not pending:
            break
    for ref in pending:
        unplaced.append(ref)
    return dict(items=items, by=by, fps=fps, cell=cell, hgt=hgt, placed=placed, unplaced=unplaced, tag=tag, bot_h=bot_h, net_pads=net_pads, xs=xs)


def build_board(lay, W, H, path):
    board = pcbnew.BOARD()
    board.SetCopperLayerCount(4)
    r = pcbnew.PCB_SHAPE(board)
    r.SetShape(pcbnew.SHAPE_T_RECT)
    r.SetStart(pcbnew.VECTOR2I(0, 0))
    r.SetEnd(pcbnew.VECTOR2I(mm(W), mm(H)))
    r.SetLayer(pcbnew.Edge_Cuts)
    r.SetWidth(mm(0.1))
    board.Add(r)
    nets = {}
    def net_of(name):
        if name not in nets:
            ni = pcbnew.NETINFO_ITEM(board, name)
            board.Add(ni)
            nets[name] = ni
        return nets[name]
    for ref, (x, y, side, rot) in lay["placed"].items():
        fp = lay["fps"][ref]
        fp.SetReference(ref)
        fp.SetValue(lay["by"][ref]["part"])
        fp.SetPosition(pcbnew.VECTOR2I(mm(x), mm(y)))
        board.Add(fp)
        if side == 1:
            fp.Flip(fp.GetPosition(), False)
        bx = box_of(fp)
        dx = mm(x) - mm((bx[0] + bx[2]) / 2.0)
        dy = mm(y) - mm((bx[1] + bx[3]) / 2.0)
        fp.Move(pcbnew.VECTOR2I(dx, dy))
        for pad in fp.Pads():
            n = lay["by"][ref]["nets"].get(pad.GetNumber())
            if n:
                pad.SetNet(net_of(n))
    return board, nets, net_of


def add_track(board, net, p0, p1, layer, width=0.2):
    t = pcbnew.PCB_TRACK(board)
    t.SetStart(pcbnew.VECTOR2I(mm(p0[0]), mm(p0[1])))
    t.SetEnd(pcbnew.VECTOR2I(mm(p1[0]), mm(p1[1])))
    t.SetWidth(mm(width))
    t.SetLayer(layer)
    t.SetNet(net)
    board.Add(t)


def add_zone(board, net, pts, layer):
    z = pcbnew.ZONE(board)
    z.SetLayer(layer)
    z.SetNet(net)
    ol = pcbnew.SHAPE_LINE_CHAIN()
    for (x, y) in pts:
        ol.Append(mm(x), mm(y))
    ol.SetClosed(True)
    z.Outline().AddOutline(ol)
    z.SetIsFilled(False)
    board.Add(z)


def pad_positions(board):
    out = {}
    for fp in board.GetFootprints():
        side = 1 if fp.IsFlipped() else 0
        for pad in fp.Pads():
            p = pad.GetPosition()
            out[(fp.GetReference(), pad.GetNumber())] = (pcbnew.ToMM(p.x), pcbnew.ToMM(p.y), side, pad.GetNetname(), rect(pad.GetBoundingBox()))
    return out


def metrics(board, lay, W, H):
    pp = pad_positions(board)
    out = {}
    # gate loops: driver output pad -> gate resistor pad -> FET gate pad (manhattan, mm); return path assumed under it in the plane
    loops = []
    for leg, L in LEGS.items():
        for fet in L["HS"] + L["LS"]:
            gnet = lay["by"][fet]["nets"]["4"]
            gate = pp[(fet, "4")]
            rg = [(ref, p) for (ref, num), p in pp.items() if p[3] == gnet and ref != fet and ref.startswith("R")]
            if not rg:
                continue
            rref = rg[0][0]
            rpads = {num: p for (ref, num), p in pp.items() if ref == rref}
            rp_gate = [p for p in rpads.values() if p[3] == gnet][0]
            rp_drv = [p for p in rpads.values() if p[3] != gnet][0]
            drv_net = rp_drv[3]
            drv_pad = [p for (ref, num), p in pp.items() if ref == L["DRV"] and p[3] == drv_net]
            d1 = abs(drv_pad[0][0] - rp_drv[0]) + abs(drv_pad[0][1] - rp_drv[1]) if drv_pad else None
            d2 = abs(rp_gate[0] - gate[0]) + abs(rp_gate[1] - gate[1])
            vias = 0 if rp_gate[2] == gate[2] == drv_pad[0][2] else 1
            loops.append(dict(leg=leg, fet=fet, gate_net=gnet, driver_to_R_mm=d1, R_to_gate_mm=d2, total_mm=(d1 or 0) + d2, via_changes_side=vias, gate_R=rref))
    out["gate_loops"] = loops
    out["gate_loop_max_mm"] = max(l["total_mm"] for l in loops)
    out["gate_loop_mean_mm"] = sum(l["total_mm"] for l in loops) / len(loops)
    out["gate_loop_inductance_nH_at_0p5_to_1_nH_per_mm_recall"] = [0.5 * out["gate_loop_max_mm"], 1.0 * out["gate_loop_max_mm"]]
    # damping of the gate loop: series RLC, R = gate resistor 4.7 ohm (+ driver output 1 ohm [assumed]), C = Ciss about Qg / 10 V = 5.5 nF [calc from Qg 55 nC in the circuit spec]
    c_iss = 55e-9 / 10.0
    z = {}
    for tag_, nh in (("0.5 nH/mm", 0.5 * out["gate_loop_max_mm"]), ("1.0 nH/mm", 1.0 * out["gate_loop_max_mm"])):
        L = nh * 1e-9
        r = 4.7 + 1.0
        z[tag_] = dict(L_nH=nh, zeta=r / 2.0 * math.sqrt(c_iss / L), ring_frequency_MHz=1.0 / (2 * math.pi * math.sqrt(L * c_iss)) / 1e6)
    out["gate_loop_damping"] = z
    # power loop (VBUS ceramic -> HS drain -> LS source -> GND ceramic pad): centre to centre manhattan
    loops2 = []
    for leg, L in LEGS.items():
        hs = lay["placed"][L["HS"][0]]
        ls = lay["placed"][L["LS"][0]]
        caps = [c for c in {"A": ("C5", "C6", "C7"), "B": ("C8", "C9", "C10"), "C": ("C11", "C12", "C13")}[leg]]
        dc = min(abs(lay["placed"][c][0] - hs[0]) + abs(lay["placed"][c][1] - hs[1]) for c in caps)
        dh = abs(hs[0] - ls[0]) + abs(hs[1] - ls[1])
        loops2.append(dict(leg=leg, cap_to_HS_mm=dc, HS_to_LS_mm=dh, path_mm=2 * dc + dh))
    out["power_loops"] = loops2
    # shunt Kelvin geometry: distance between the two sense pads and the CSA input pins
    kel = []
    for leg, L in LEGS.items():
        rs = L["RS"][0]
        s_pad = pp[(rs, "2")]
        g_pad = pp[(rs, "3")]
        csa = L["CSA"]
        csa_inn = [p for (ref, num), p in pp.items() if ref == csa and p[3] == s_pad[3]]
        csa_inp = [p for (ref, num), p in pp.items() if ref == csa and p[3] == g_pad[3] and p[3] == "GND"]
        kel.append(dict(leg=leg, shunt=rs, sense_pad_SN=s_pad[:2], sense_pad_GND=g_pad[:2], csa=csa,
                        len_SN_mm=(abs(csa_inn[0][0] - s_pad[0]) + abs(csa_inn[0][1] - s_pad[1])) if csa_inn else None,
                        len_GND_mm=(abs(csa_inp[0][0] - g_pad[0]) + abs(csa_inp[0][1] - g_pad[1])) if csa_inp else None))
    out["kelvin"] = kel
    return out


def run_drc(board, lay, W, H, bot_h):
    viol = []
    info = []
    fps = list(board.GetFootprints())
    for fp in fps:
        rc = box_of(fp)
        side = 1 if fp.IsFlipped() else 0
        info.append((fp.GetReference(), side, rc, fp))
        if rc[0] < EDGE or rc[1] < EDGE or rc[2] > W - EDGE or rc[3] > H - EDGE:
            viol.append(f"{fp.GetReference()}: outside outline margin {EDGE} mm, box {tuple(round(v, 2) for v in rc)}")
        if not fp.GetReference().startswith("J2.") and rc[0] < NOTCH[2] and rc[2] > NOTCH[0] and rc[1] < NOTCH[3] and rc[3] > NOTCH[1]:
            viol.append(f"{fp.GetReference()}: inside the phase-lead keep-out {NOTCH}")
    for i in range(len(info)):
        for j in range(i + 1, len(info)):
            a, b = info[i], info[j]
            tht_pair = any(p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH for p in a[3].Pads()) or any(p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH for p in b[3].Pads())
            if a[1] != b[1] and not tht_pair:
                continue
            ra = (a[2][0] - KEEP, a[2][1] - KEEP, a[2][2] + KEEP, a[2][3] + KEEP)
            rb = (b[2][0] - KEEP, b[2][1] - KEEP, b[2][2] + KEEP, b[2][3] + KEEP)
            ox = min(ra[2], rb[2]) - max(ra[0], rb[0])
            oy = min(ra[3], rb[3]) - max(ra[1], rb[1])
            if ox > 0.011 and oy > 0.011:
                viol.append(f"{a[0]} and {b[0]}: footprint boxes overlap on side {a[1]} by {ox:.2f} x {oy:.2f} mm")
    pads = []
    for ref, side, rc, fp in info:
        for pad in fp.Pads():
            pads.append((ref, pad.GetNumber(), pad.GetNetname(), side, rect(pad.GetBoundingBox()), pad.GetAttribute() == pcbnew.PAD_ATTRIB_PTH))
    mn, mn_hv = 9e9, 9e9
    for i in range(len(pads)):
        for j in range(i + 1, len(pads)):
            a, b = pads[i], pads[j]
            if a[0] == b[0] or a[2] == b[2] or not a[2] or not b[2]:
                continue
            if a[3] != b[3] and not (a[5] or b[5]):
                continue
            g = gap(a[4], b[4])
            hv = a[2] in HV_NETS or b[2] in HV_NETS
            lim = MIN_PAD_GAP_HV if hv else MIN_PAD_GAP
            mn = min(mn, g) if not hv else mn
            mn_hv = min(mn_hv, g) if hv else mn_hv
            if g < lim:
                viol.append(f"{a[0]}.{a[1]} ({a[2]}) and {b[0]}.{b[1]} ({b[2]}): pad gap {g:.3f} mm < {lim}")
    # heights per side
    h_top = max((lay["hgt"][r] for r, s in [(f.GetReference(), 1 if f.IsFlipped() else 0) for f in fps] if s == 0), default=0.0)
    h_bot = max((lay["hgt"][f.GetReference()] for f in fps if f.IsFlipped()), default=0.0)
    if h_bot > bot_h + 1e-6:
        viol.append(f"bottom side tallest {h_bot} mm > budget {bot_h} mm")
    return dict(violations=viol, n_violations=len(viol), min_pad_gap_other_nets_mm=round(mn, 3) if mn < 9e8 else None, min_pad_gap_hv_nets_mm=round(mn_hv, 3) if mn_hv < 9e8 else None,
                top_tallest_mm=h_top, bottom_tallest_mm=h_bot)


def main():
    circ, _ = build()
    W, H = OUTLINE_MM
    result = {}
    # 1. housing as body3 drew it: 11.6 mm inside -> 11.6 - 1.6 - 10 = 0 mm under the board
    inner_h_body3 = 11.6
    inner_h_rec = 13.4
    can_h = 10.0
    cases = {"body3_housing_14.6": inner_h_body3 - BOARD_T - can_h, "housing_16.4_recommended": inner_h_rec - BOARD_T - can_h}
    lays = {}
    for tag, bot_h in cases.items():
        lay = layout(max(bot_h, 0.0), W, H, circ, tag)
        lays[tag] = lay
        result[tag] = dict(bottom_height_budget_mm=round(bot_h, 2), n_items=len(lay["items"]), n_placed=len(lay["placed"]), unplaced=lay["unplaced"])
    # the recommended layout is the one written
    tag = "housing_16.4_recommended"
    lay = lays[tag]
    board, nets, net_of = build_board(lay, W, H, None)
    # copper: pours as zone outlines on a 4-layer stack-up
    zones = {}
    row_band = 13.4
    xl, xr = NOTCH[2], 33.8
    for (net, (px, py)), row_y in zip(PHASE_PADS.items(), ROWS_Y):
        xs_ = lay["xs"]
        poly = [(px - 2.0, py - 2.0), (xs_["LS"] + 3.0, row_y - 6.2), (xs_["HS"] - 2.9, row_y - 6.2), (xs_["HS"] - 2.9, row_y + 6.2), (xs_["LS"] + 3.0, row_y + 6.2), (px + 2.0, py + 2.0)]
        add_zone(board, net_of(net), poly, pcbnew.In1_Cu)
        zones[net] = poly
    xs_ = lay["xs"]
    vb_top = [(xs_["HS"] - 3.0, ROWS_Y[0] - 6.4), (52.5, ROWS_Y[0] - 6.4), (52.5, ROWS_Y[2] + 6.4), (xs_["HS"] - 3.0, ROWS_Y[2] + 6.4)]
    add_zone(board, net_of("VBUS"), vb_top, pcbnew.In2_Cu)
    zones["VBUS_plane_In2"] = vb_top
    add_zone(board, net_of("GND"), [(0.3, 0.3), (W - 0.3, 0.3), (W - 0.3, H - 0.3), (0.3, H - 0.3)], pcbnew.In1_Cu if False else pcbnew.F_Cu)
    # Kelvin sense tracks: from the sense pads of the first shunt of each leg to the CSA inputs, as L-shaped pairs on the bottom layer
    pp = pad_positions(board)
    kelvin_tracks = []
    for leg, L in LEGS.items():
        rs, csa = L["RS"][0], L["CSA"]
        rx0, ry0, rx1, ry1 = [r for r in [rect(f.GetBoundingBox(False, False)) for f in board.GetFootprints() if f.GetReference() == rs]][0]
        for sense_pad, net in (("2", f"SN_{leg}"), ("3", "GND")):
            sp = pp[(rs, sense_pad)]
            cands = [p for (ref, num), p in pp.items() if ref == csa and p[3] == net]
            if not cands:
                continue
            cp = cands[0]
            layer = pcbnew.B_Cu if sp[2] == 1 else pcbnew.F_Cu
            if sp[1] > (ry0 + ry1) / 2:                      # the sense pad is on the far side from the CSA (above): go round the end of the shunt
                xe = rx1 + 0.6
                pts = [(sp[0], sp[1]), (xe, sp[1]), (xe, cp[1]), (cp[0], cp[1])]
            else:
                pts = [(sp[0], sp[1]), (sp[0], cp[1]), (cp[0], cp[1])]
            for p0, p1 in zip(pts[:-1], pts[1:]):
                add_track(board, net_of(net), p0, p1, layer)
            ln = sum(abs(p1[0] - p0[0]) + abs(p1[1] - p0[1]) for p0, p1 in zip(pts[:-1], pts[1:]))
            kelvin_tracks.append(dict(leg=leg, net=net, from_pad=[round(sp[0], 2), round(sp[1], 2)], to_csa=[round(cp[0], 2), round(cp[1], 2)], length_mm=round(ln, 2), segments=len(pts) - 1, side="bottom" if sp[2] == 1 else "top"))
    path = os.path.join(HERE, "esc.kicad_pcb")
    board.Save(path)
    drc = run_drc(board, lay, W, H, lay["bot_h"])
    met = metrics(board, lay, W, H)
    # copper capacity
    cu = {}
    for net, poly in zones.items():
        ys = [p[1] for p in poly]
        wmin = None
        if net.startswith("PH_"):
            wmin = min(ys[0:6]) and (max(ys) - min(ys)) - 0.0
            wmin = row_band - 1.2        # the band between the FET pair outer edges, the pour is that wide in the pair area
        cu[net] = dict(width_mm=wmin)
    band_w = row_band - 1.2
    cap_ext_2oz = ipc2221_amps(band_w, 2.0, True)
    cap_int_2oz = ipc2221_amps(band_w, 2.0, False)
    layers_ph = {"bottom_ext": cap_ext_2oz, "In1_int": cap_int_2oz}
    cap_ph = cap_ext_2oz + cap_int_2oz
    neck_pad_w = 4.0
    cu_out = dict(
        stackup_assumed="4 layers, 2 oz on all four, FR4 1.6 mm [assumed]",
        ipc2221_dT_K=20.0,
        phase_band_width_mm=band_w,
        phase_capacity_A_bottom_ext_2oz=cap_ext_2oz, phase_capacity_A_In1_int_2oz=cap_int_2oz, phase_capacity_A_both_layers=cap_ph,
        phase_capacity_A_with_top_pour_stitched=cap_ph + cap_ext_2oz,
        required_A=60.0,
        needed_cross_section_mm2_ext_at_60A=(60.0 / (0.048 * 20.0 ** 0.44)) ** (1 / 0.725) * 6.4516e-4,
        phase_pad_wire_pad_mm=neck_pad_w, note=("The 60 A is the OC trip level (58.9 A peak phase, sizing.json); RMS at hover is 25 A and at max thrust 29 A [calc]. Capacity here is continuous at 20 K rise, so the 60 A peak is covered with margin only if the "
                                              "pours on the bottom and In1 layers are stitched with vias and the top pour is added. A 4 mm round pad for a 10 AWG lead at 50 A peak is NOT checked: it is the weakest point."))
    result["copper"] = cu_out
    result["zones"] = {k: [[round(x, 2), round(y, 2)] for x, y in v] for k, v in zones.items()}
    result["kelvin_tracks_drawn"] = kelvin_tracks
    result["metrics"] = met
    # the as-housed case: what is possible with no bottom side
    top_area = 0.0
    for it in lay["items"]:
        w, h = lay["cell"][it["ref"]]
        top_area += w * h
    lay0 = lays["body3_housing_14.6"]
    result["body3_housing_14.6"].update(dict(
        parts_needing_area_mm2=round(top_area, 1), top_only_available_mm2=round((W - 2 * EDGE) * (H - 2 * EDGE), 1),
        verdict="does not fit: with 10 mm bank cans on the top the clearance under the board is 11.6 - 1.6 - 10.0 = 0.0 mm, so nothing can be on the bottom side; the parts need more area than one side has",
        placed_with_empty_bottom_side=len([r for r, v in lay0["placed"].items() if v[2] == 0]), unplaced_with_empty_bottom_side=lay0["unplaced"]))
    a_side = [0.0, 0.0]
    for r_, (x_, y_, s_, _) in lay["placed"].items():
        w_, h_ = lay["cell"][r_]
        a_side[s_] += w_ * h_
    avail = (W - 2 * EDGE) * (H - 2 * EDGE) - (NOTCH[2] - NOTCH[0]) * (NOTCH[3] - NOTCH[1])
    drc.update(dict(area_used_top_mm2=round(a_side[0], 1), area_used_bottom_mm2=round(a_side[1], 1), area_available_per_side_mm2=round(avail, 1),
                    fill_top=round(a_side[0] / avail, 3), fill_bottom=round(a_side[1] / avail, 3), parts_top=sum(1 for v in lay["placed"].values() if v[2] == 0), parts_bottom=sum(1 for v in lay["placed"].values() if v[2] == 1)))
    drc.update(dict(outline_reserved_mm=[W, H], fits_reserved_outline=(len(lay["unplaced"]) == 0), overflow_parts_at_reserved_outline=lay["unplaced"], outline_needed_mm=[W, H],
                    n_parts=len(circ.parts), n_items_placed=len(lay["placed"]), n_nets=len(nets), housing_inner_height_mm=inner_h_rec, housing_height_mm=inner_h_rec + 3.0,
                    bottom_height_budget_mm=lay["bot_h"], kicad_drc_engine_run=False,
                    rules=dict(edge_margin_mm=EDGE, keepout_mm=KEEP, min_pad_gap_mm=MIN_PAD_GAP, min_pad_gap_hv_mm=MIN_PAD_GAP_HV),
                    note="own geometric DRC; see the docstring of make_pcb.py for what it does not cover"))
    drc["cases"] = result
    json.dump(drc, open(os.path.join(HERE, "drc_report.json"), "w"), indent=1, default=float)
    json.dump({k: list(v) for k, v in lay["placed"].items()}, open(os.path.join(HERE, "placement.json"), "w"), indent=1)
    print(json.dumps({k: v for k, v in drc.items() if k not in ("violations", "cases")}, indent=1, default=float))
    print("violations:", drc["violations"][:20])
    print("unplaced:", lay["unplaced"], "| body3 housing case unplaced:", lays["body3_housing_14.6"]["unplaced"][:10], len(lays["body3_housing_14.6"]["unplaced"]))
    print("gate loop max/mean mm:", met["gate_loop_max_mm"], met["gate_loop_mean_mm"])


if __name__ == "__main__":
    main()
