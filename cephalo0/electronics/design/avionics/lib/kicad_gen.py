"""KiCad 7 schematic generator (from a Circuit), ERC, exports, netlist consistency check.

The schematic uses net labels for connectivity: every connected pin gets a 2.54 mm wire stub and a local label with the
net name (ground nets get a GND power symbol).  Same net name = same net.  Parts are placed at Part.pos (mm, multiples of 2.54).
"""
from __future__ import annotations

import copy
import json
import math
import os
import re
import shutil
import subprocess
import uuid
import xml.etree.ElementTree as ET
from typing import Dict, List, Optional, Tuple

from kiutils.items.common import Effects, Fill, Font, Justify, PageSettings, Position, Property, Stroke, TitleBlock
from kiutils.items.schitems import (Connection, LocalLabel, NoConnect, Rectangle, SchematicSymbol, SymbolInstance, Text)
from kiutils.schematic import Schematic
from kiutils.symbol import Symbol, SymbolLib

from .circuit import Circuit, Part
from . import kicad_sym

SYMDIR = "/usr/share/kicad/symbols"
NS = uuid.UUID("c0ffee00-0000-4000-8000-0000ce9a1a00")
STUB = 2.54
LAYOUT_PROBLEMS: List[str] = []      # filled by write_schematic: stubs that touch other nets
_LIBCACHE: Dict[str, SymbolLib] = {}



def _uid(*parts) -> str:
    return str(uuid.uuid5(NS, "/".join(str(p) for p in parts)))


def _load_symbol(lib_id: str) -> Symbol:
    lib, name = lib_id.split(":")
    if lib not in _LIBCACHE:
        path = kicad_sym.SYM_LIB_PATH if lib == "Cephalo0" else os.path.join(SYMDIR, lib + ".kicad_sym")
        _LIBCACHE[lib] = SymbolLib.from_file(path)
    for s in _LIBCACHE[lib].symbols:
        if s.entryName == name:
            sym = copy.deepcopy(s)
            sym.libraryNickname = lib
            return sym
    raise KeyError(lib_id)


def _pins(sym: Symbol):
    out = []
    for u in sym.units:
        for p in u.pins:
            out.append(p)
    out += list(sym.pins)
    return out


def _rot(x: float, y: float, rot: int) -> Tuple[float, float]:
    """symbol-local (y up) -> offset in schematic (y down), visual counter-clockwise rotation rot degrees."""
    ly = -y
    c, s = round(math.cos(math.radians(rot))), round(math.sin(math.radians(rot)))
    return (x * c + ly * s, -x * s + ly * c)


def _eff(h=1.27, justify: Optional[str] = None, hide=False, vjust: Optional[str] = None) -> Effects:
    j = Justify()
    if justify:
        j.horizontally = justify
    if vjust:
        j.vertically = vjust
    return Effects(font=Font(height=h, width=h), justify=j, hide=hide)


def _bbox(sym: Symbol):
    xs, ys = [], []
    for p in _pins(sym):
        xs.append(p.position.X); ys.append(p.position.Y)
    for u in sym.units:
        for g in u.graphicItems:
            for attr in ("start", "end", "center"):
                pt = getattr(g, attr, None)
                if pt is not None:
                    xs.append(pt.X); ys.append(pt.Y)
            for pt in getattr(g, "points", []) or []:
                xs.append(pt.X); ys.append(pt.Y)
    return min(xs), min(ys), max(xs), max(ys)


def write_schematic(circ: Circuit, path: str, paper: str = "A3", project: Optional[str] = None) -> str:
    outdir = os.path.dirname(os.path.abspath(path))
    os.makedirs(outdir, exist_ok=True)
    project = project or os.path.splitext(os.path.basename(path))[0]
    kicad_sym.write_library()                      # lib/Cephalo0.kicad_sym (source for the lib_symbols section)
    shutil.copy(kicad_sym.SYM_LIB_PATH, os.path.join(outdir, "Cephalo0.kicad_sym"))   # project copy referenced by sym-lib-table
    with open(os.path.join(outdir, "sym-lib-table"), "w") as f:
        f.write('(sym_lib_table\n  (lib (name "Cephalo0")(type "KiCad")(uri "${KIPRJMOD}/Cephalo0.kicad_sym")(options "")(descr "Cephalo-0 generic blocks"))\n)\n')
    with open(os.path.join(outdir, project + ".kicad_pro"), "w") as f:
        json.dump({"meta": {"filename": project + ".kicad_pro", "version": 1}}, f)

    sch = Schematic.create_new()
    sch.version = "20211123"
    sch.generator = "eeschema"
    sch.uuid = _uid(project, "sheet")
    sch.paper = PageSettings(paperSize=paper)
    sch.titleBlock = TitleBlock(title=circ.title, revision=circ.rev, company="Cephalo-0",
                                comments={1: circ.comment[:90], 2: "generated from the Python circuit description (lib/circuit.py)"})

    _LIBCACHE.pop('Cephalo0', None)
    used_ids = {p.pdef.symbol for p in circ.parts.values()} | {"power:GND", "power:PWR_FLAG"}
    for lid in sorted(used_ids):
        sch.libSymbols.append(_load_symbol(lid))
    libsyms = {s.libId: s for s in sch.libSymbols}

    # auto positions for parts without one
    auto = 0
    for p in circ.parts.values():
        if p.pos is None:
            p.pos = (25.4 + 38.1 * (auto % 8), 50.8 + 40.64 * (auto // 8))
            auto += 1

    def add_label(x, y, name, angle):
        just = "right" if angle == 180 else ("left" if angle == 0 else None)
        sch.labels.append(LocalLabel(text=name, position=Position(x, y, angle), effects=_eff(1.27, just, vjust="bottom"),
                                     uuid=_uid(project, "label", name, x, y)))

    def add_wire(x1, y1, x2, y2):
        sch.graphicalItems.append(Connection(type="wire", points=[Position(x1, y1), Position(x2, y2)],
                                             stroke=Stroke(width=0, type="default"), uuid=_uid(project, "wire", x1, y1, x2, y2)))

    gnd_syms = 0
    stubs = []      # (net, x1, y1, x2, y2)
    pinpts = []     # (net or None, x, y, ref.pin)
    for p in circ.parts.values():
        lid = p.pdef.symbol
        ls = libsyms[lid]
        X, Y = p.pos
        lib, name = lid.split(":")
        sp = SchematicSymbol(libraryNickname=lib, entryName=name, position=Position(X, Y, p.rot), unit=1,
                             inBom=not p.dnp, onBoard=True, uuid=_uid(project, "sym", p.ref))
        x0, y0, x1, y1 = _bbox(ls)
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        vertical2 = len(p.pdef.pins) == 2 and abs(x1 - x0) < 6
        rx, ry = _rot(cx, cy, p.rot)
        if vertical2 and p.rot in (0, 180):
            tx, ty, jus = X + (x1 - cx) + 1.5 + 0, Y, "left"
            pr = [("Reference", p.ref, (tx, ty - 1.27)), ("Value", p.value or p.pdef.key, (tx, ty + 1.27))]
        else:
            pl = _pins(ls)
            top_m = 9.0 if any(abs(q.position.Y - y1) < 0.01 and abs(q.position.X) < 20 and (q.position.angle or 0) == 270 for q in pl) else 2.5
            bot_m = 9.0 if any(abs(q.position.Y - y0) < 0.01 and (q.position.angle or 0) == 90 for q in pl) else 2.5
            if p.rot in (90, 270):
                top_m = bot_m = 2.5
            if len(p.pdef.pins) == 2 and "GND" in p.nets.values():
                bot_m = max(bot_m, 8.0)        # a GND symbol hangs below the pin; keep the value text clear of it
            half = (y1 - y0) / 2
            pr = [("Reference", p.ref, (X + rx, Y + ry - half - top_m)), ("Value", p.value or p.pdef.key, (X + rx, Y + ry + half + bot_m))]
            jus = None
        props = []
        for i, (k, v, (px, py)) in enumerate(pr):
            props.append(Property(k, v, i, Position(round(px / 1.27) * 1.27, round(py / 1.27) * 1.27, 0), _eff(1.27, jus)))
        props.append(Property("Footprint", p.footprint, 2, Position(X, Y, 0), _eff(1.27, hide=True)))
        props.append(Property("Datasheet", "~", 3, Position(X, Y, 0), _eff(1.27, hide=True)))
        if p.mpn_verified and p.mpn:
            props.append(Property("MPN", p.mpn, 4, Position(X, Y, 0), _eff(1.27, hide=True)))
        if p.spec:
            props.append(Property("Spec", p.spec, 5, Position(X, Y, 0), _eff(1.27, hide=True)))
        sp.properties = props
        for pin in _pins(ls):
            sp.pins[pin.number] = _uid(project, "pin", p.ref, pin.number)
        sch.schematicSymbols.append(sp)
        sch.symbolInstances.append(SymbolInstance(path="/" + sch.uuid, reference=p.ref, unit=1, value=p.value or p.pdef.key,
                                                  footprint=p.footprint))
        # stubs, labels
        num2pin = {pp.number: pp for pp in _pins(ls)}
        for lname, num in p.pdef.pins.items():
            pp = num2pin[num]
            dx, dy = _rot(pp.position.X, pp.position.Y, p.rot)
            px, py = round(X + dx, 4), round(Y + dy, 4)
            a = pp.position.angle if pp.position.angle is not None else 0
            ux, uy = math.cos(math.radians(a + 180)), math.sin(math.radians(a + 180))
            ox, oy = _rot(ux, uy, p.rot)
            ox, oy = round(ox), round(oy)
            pinpts.append((p.nets.get(lname), px, py, f"{p.ref}.{lname}"))
            if lname in p.nc:
                sch.noConnects.append(NoConnect(position=Position(px, py), uuid=_uid(project, "nc", p.ref, num)))
                continue
            net = p.nets.get(lname)
            if net is None:
                continue
            ex, ey = round(px + ox * STUB, 4), round(py + oy * STUB, 4)
            add_wire(px, py, ex, ey)
            stubs.append((net, min(px, ex), min(py, ey), max(px, ex), max(py, ey), f"{p.ref}.{lname}"))
            if net == "GND":
                g = SchematicSymbol(libraryNickname="power", entryName="GND", position=Position(ex, ey, 0), unit=1, inBom=False, onBoard=True,
                                    uuid=_uid(project, "gnd", p.ref, num))
                gnd_syms += 1
                g.properties = [Property("Reference", f"#PWR{gnd_syms:03d}", 0, Position(ex, ey + 6.35, 0), _eff(1.27, hide=True)),
                                Property("Value", "GND", 1, Position(ex, ey + 3.81, 0), _eff(1.27)),
                                Property("Footprint", "", 2, Position(ex, ey, 0), _eff(1.27, hide=True)),
                                Property("Datasheet", "", 3, Position(ex, ey, 0), _eff(1.27, hide=True))]
                g.pins["1"] = _uid(project, "gndpin", p.ref, num)
                sch.schematicSymbols.append(g)
                sch.symbolInstances.append(SymbolInstance(path="/" + sch.uuid, reference=f"#PWR{gnd_syms:03d}", unit=1, value="GND"))
            else:
                ang = {(1, 0): 0, (-1, 0): 180, (0, -1): 90, (0, 1): 270}[(ox, oy)]
                add_label(ex, ey, net, ang)

    # PWR_FLAG for the power nets, placed in a row along the bottom of the drawing
    flags = list(circ.power_nets)
    if any("GND" in p.nets.values() for p in circ.parts.values()) and "GND" not in flags:
        flags.append("GND")
    ymax = max(p.pos[1] for p in circ.parts.values()) + 40.64
    for i, net in enumerate(flags):
        fx, fy = 25.4 + 22.86 * i, ymax
        f = SchematicSymbol(libraryNickname="power", entryName="PWR_FLAG", position=Position(fx, fy, 0), unit=1, inBom=False, onBoard=True,
                            uuid=_uid(project, "flag", net))
        f.properties = [Property("Reference", f"#FLG{i + 1:02d}", 0, Position(fx, fy - 3.81, 0), _eff(1.27, hide=True)),
                        Property("Value", "PWR_FLAG", 1, Position(fx, fy - 3.81, 0), _eff(1.27)),
                        Property("Footprint", "", 2, Position(fx, fy, 0), _eff(1.27, hide=True)),
                        Property("Datasheet", "~", 3, Position(fx, fy, 0), _eff(1.27, hide=True))]
        f.pins["1"] = _uid(project, "flagpin", net)
        sch.schematicSymbols.append(f)
        sch.symbolInstances.append(SymbolInstance(path="/" + sch.uuid, reference=f"#FLG{i + 1:02d}", unit=1, value="PWR_FLAG"))
        add_label(fx, fy, net, 270) if net != "GND" else None
        if net == "GND":
            # flag on ground: wire to a GND symbol
            add_wire(fx, fy, fx, fy + STUB)
            g = SchematicSymbol(libraryNickname="power", entryName="GND", position=Position(fx, fy + STUB, 0), unit=1, inBom=False, onBoard=True,
                                uuid=_uid(project, "gndflag"))
            gnd_syms += 1
            g.properties = [Property("Reference", f"#PWR{gnd_syms:03d}", 0, Position(fx, fy + 6, 0), _eff(1.27, hide=True)),
                            Property("Value", "GND", 1, Position(fx, fy + 6.35, 0), _eff(1.27)),
                            Property("Footprint", "", 2, Position(fx, fy, 0), _eff(1.27, hide=True)),
                            Property("Datasheet", "", 3, Position(fx, fy, 0), _eff(1.27, hide=True))]
            g.pins["1"] = _uid(project, "gndflagpin")
            sch.schematicSymbols.append(g)
            sch.symbolInstances.append(SymbolInstance(path="/" + sch.uuid, reference=f"#PWR{gnd_syms:03d}", unit=1, value="GND"))

    for (x, y, w, h, title) in circ.sections:
        sch.shapes.append(Rectangle(start=Position(x, y), end=Position(x + w, y + h),
                                    stroke=Stroke(width=0.2, type="dash"), fill=Fill(type="none"), uuid=_uid(project, "sec", title)))
        sch.texts.append(Text(text=title, position=Position(x + 2.54, y + 3.81, 0), effects=_eff(2.0, "left"), uuid=_uid(project, "sect", title)))
    for i, (x, y, t) in enumerate(circ.notes):
        sch.texts.append(Text(text=t, position=Position(x, y, 0), effects=_eff(1.5, "left"), uuid=_uid(project, "note", i)))
    sch.to_file(path)
    problems = []
    for i in range(len(stubs)):
        a = stubs[i]
        for j in range(i + 1, len(stubs)):
            b = stubs[j]
            if a[0] != b[0] and a[1] <= b[3] + 1e-6 and b[1] <= a[3] + 1e-6 and a[2] <= b[4] + 1e-6 and b[2] <= a[4] + 1e-6:
                problems.append(f"stub of {a[5]} ({a[0]}) touches stub of {b[5]} ({b[0]})")
        for (n, x, y, nm) in pinpts:
            if n != a[0] and nm != a[5] and a[1] - 1e-6 <= x <= a[3] + 1e-6 and a[2] - 1e-6 <= y <= a[4] + 1e-6:
                problems.append(f"stub of {a[5]} ({a[0]}) touches pin {nm} ({n})")
    LAYOUT_PROBLEMS[:] = problems
    return path


# ---- kicad-cli wrappers ----------------------------------------------------------------------------
def _run(cmd: List[str], timeout=180) -> subprocess.CompletedProcess:
    env = dict(os.environ)
    env.setdefault("HOME", "/tmp")
    return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, env=env)


def export_png(sch_path: str, out_png: str, dpi: int = 150, frame: bool = False) -> str:
    """kicad-cli 7 exports PDF/SVG only: sheet -> pdf (no drawing frame) -> pdftoppm -> trim with ImageMagick."""
    d = os.path.dirname(os.path.abspath(out_png))
    pdf_dir = os.path.join(d, "_pdf")
    os.makedirs(pdf_dir, exist_ok=True)
    pdf = os.path.join(pdf_dir, "sheet.pdf")
    cmd = ["kicad-cli", "sch", "export", "pdf", "-o", pdf] + ([] if frame else ["-e"]) + [sch_path]
    r = _run(cmd)
    if not os.path.exists(pdf):
        raise RuntimeError("pdf export failed " + r.stdout + r.stderr)
    base = out_png[:-4]
    subprocess.run(["pdftoppm", "-png", "-r", str(dpi), "-singlefile", pdf, base], capture_output=True, text=True)
    if not frame:
        subprocess.run(["convert", out_png, "-trim", "+repage", "-bordercolor", "white", "-border", "30", out_png], capture_output=True)
    shutil.copy(pdf, base + ".pdf")
    shutil.rmtree(pdf_dir, ignore_errors=True)
    return out_png


def export_svg(sch_path: str, out_dir: str) -> List[str]:
    os.makedirs(out_dir, exist_ok=True)
    _run(["kicad-cli", "sch", "export", "svg", "-o", out_dir, sch_path])
    return [os.path.join(out_dir, f) for f in os.listdir(out_dir) if f.endswith(".svg")]


def export_netlist_xml(sch_path: str, out_xml: str) -> str:
    r = _run(["kicad-cli", "sch", "export", "netlist", "--format", "kicadxml", "-o", out_xml, sch_path])
    if not os.path.exists(out_xml):
        raise RuntimeError("netlist export failed " + r.stdout + r.stderr)
    return out_xml


def parse_kicad_netlist(xml_path: str) -> Dict[str, Dict[str, str]]:
    """{ref: {pin number: net name}} from the kicadxml netlist (power symbols excluded)."""
    root = ET.parse(xml_path).getroot()
    res: Dict[str, Dict[str, str]] = {}
    for net in root.iter("net"):
        name = net.get("name")
        for node in net.iter("node"):
            ref = node.get("ref")
            if ref.startswith("#"):
                continue
            res.setdefault(ref, {})[node.get("pin")] = name
    return res


def _norm_net(n: str) -> str:
    n = n.strip().lstrip("/").lower()
    return "gnd" if n in ("gnd", "0") else n


def compare_connectivity(circ: Circuit, kicad_xml: str, spice_text: str) -> Dict:
    """Compare the KiCad schematic netlist with the SPICE netlist text.
    Compared: for every (ref, pin) the net it is on in KiCad and in SPICE, as a partition of the pin set (names may differ
    by case or by the SPICE node sanitising) and also by name after the same sanitising."""
    kc = parse_kicad_netlist(kicad_xml)
    sp = circ.parse_spice_connectivity(spice_text)
    # pin sets from KiCad: ref/pin number -> net ; from SPICE: ref/logical pin -> node, mapped to the pin number
    k_pin: Dict[Tuple[str, str], str] = {}
    for ref, d in kc.items():
        for pin, net in d.items():
            k_pin[(ref, pin)] = net
    s_pin: Dict[Tuple[str, str], str] = {}
    for ref, d in sp.items():
        p = circ.parts[ref]
        for lname, node in d.items():
            if lname in p.pdef.pins and lname in p.nets:
                s_pin[(ref, p.pdef.pins[lname])] = node
    # parts with no SPICE element (connectors): take their nets from the circuit description in the SPICE-side
    # comparison by the node name rule, so the partition covers every pin on every net
    for ref, p in circ.parts.items():
        if p.pdef.spice_kind == "none" or p.dnp:
            for lname, net in p.nets.items():
                s_pin[(ref, p.pdef.pins[lname])] = circ.spice_node(net)
    problems = []
    only_k = sorted(set(k_pin) - set(s_pin))
    only_s = sorted(set(s_pin) - set(k_pin))
    # connected pins in KiCad that are alone on an unnamed net ("unconnected-(...)") are the nc pins: ignore them
    only_k = [x for x in only_k if not k_pin[x].lower().startswith("unconnected")]
    if only_k:
        problems.append(f"pins on KiCad nets but not in SPICE: {only_k[:10]}")
    if only_s:
        problems.append(f"pins in SPICE but not on KiCad nets: {only_s[:10]}")
    # partition comparison
    def part(d):
        g: Dict[str, set] = {}
        for k, net in d.items():
            g.setdefault(net, set()).add(k)
        return {frozenset(v) for v in g.values()}
    common = set(k_pin) & set(s_pin)
    kp = part({k: k_pin[k] for k in common})
    spp = part({k: s_pin[k] for k in common})
    if kp != spp:
        problems.append("nets differ as pin groups: %d only in KiCad, %d only in SPICE" % (len(kp - spp), len(spp - kp)))
        problems.append("example KiCad-only group: %s" % sorted(list(kp - spp)[0])[:8] if kp - spp else "")
    # name check
    name_diff = []
    for k in common:
        a = re.sub(r"[^a-z0-9_]", "_", _norm_net(k_pin[k]).replace("+", "p").replace("-", "n"))
        b = _norm_net(s_pin[k]) if s_pin[k] != "0" else "gnd"
        if a != b:
            name_diff.append((k, k_pin[k], s_pin[k]))
    n_nets = len(kp)
    return {"ok": not problems, "problems": [p for p in problems if p], "pins_compared": len(common), "nets_compared": n_nets,
            "kicad_pins": len(k_pin), "spice_pins": len(s_pin), "name_mismatches": name_diff[:10], "n_name_mismatches": len(name_diff)}


def flagged_nets(sch_path: str) -> set:
    """Nets that carry a PWR_FLAG (kicad-cli leaves power symbols out of the netlist, so read them from the sheet)."""
    sch = Schematic.from_file(sch_path)
    flags = [sp for sp in sch.schematicSymbols if sp.entryName == "PWR_FLAG"]
    labels = {(round(l.position.X, 3), round(l.position.Y, 3)): l.text for l in sch.labels}
    gnd = {(round(sp.position.X, 3), round(sp.position.Y, 3)) for sp in sch.schematicSymbols if sp.entryName == "GND"}
    wires = [w for w in sch.graphicalItems if getattr(w, "type", "") == "wire"]
    res = set()
    for f in flags:
        k = (round(f.position.X, 3), round(f.position.Y, 3))
        if k in labels:
            res.add(labels[k].lower())
        else:
            for w in wires:
                pts = [(round(p.X, 3), round(p.Y, 3)) for p in w.points]
                if k in pts:
                    other = pts[1] if pts[0] == k else pts[0]
                    if other in gnd:
                        res.add("gnd")
    return res
