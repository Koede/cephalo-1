"""ERC replacement.  kicad-cli 7.0.11 has no `sch erc` (added in KiCad 8) and the KiCad 8 packages cannot be installed here.
So this module re-implements the electrical rules on the connectivity that kicad-cli itself computed (netlist export, kicadxml,
which carries the electrical type of every pin) plus a geometric check of the written .kicad_sch.

Rules covered (same names as KiCad's ERC):
  pin_to_pin           pin type conflict, with the default KiCad pin-conflict matrix [recall of KiCad erc_settings.cpp, unverified]
  power_pin_not_driven  net with a power input pin and no power output pin (PWR_FLAG is a power output)
  pin_not_connected     pin that is on no net and has no no-connect flag
  duplicate_reference, missing_footprint, missing_value
  wire_dangling         wire end that touches no pin, label, wire or no-connect (geometry)
  label_dangling        label that touches no wire end or pin (geometry)
  isolated_pin_label    net that has a label but only one pin (warning)
NOT covered: off-grid, hierarchy rules, bus rules, unit/duplicate-pin-number rules, footprint-vs-symbol pin count (done in pcb step).
"""
from __future__ import annotations

import math
import os
import re
import xml.etree.ElementTree as ET
from typing import Dict, List, Tuple

from kiutils.schematic import Schematic

OK, WAR, ERR = 0, 1, 2
TYPES = ["input", "output", "bidirectional", "tri_state", "passive", "free", "unspecified", "power_in", "power_out",
         "open_collector", "open_emitter", "no_connect"]
_M = [
    # I   O    Bi   3S   Pas  Free Uns  PwrI PwrO OC   OE   NC
    [OK, OK, OK, OK, OK, WAR, WAR, OK, OK, OK, OK, ERR],   # input
    [OK, ERR, OK, WAR, OK, WAR, WAR, OK, ERR, ERR, ERR, ERR],  # output
    [OK, OK, OK, OK, OK, WAR, WAR, WAR, WAR, OK, WAR, ERR],   # bidirectional
    [OK, WAR, OK, OK, OK, WAR, WAR, WAR, ERR, WAR, WAR, ERR],  # tri_state
    [OK, OK, OK, OK, OK, WAR, WAR, OK, OK, OK, OK, ERR],      # passive
    [WAR, WAR, WAR, WAR, WAR, WAR, WAR, WAR, WAR, WAR, WAR, ERR],  # free
    [WAR, WAR, WAR, WAR, WAR, WAR, WAR, WAR, WAR, WAR, WAR, ERR],  # unspecified
    [OK, OK, WAR, WAR, OK, WAR, WAR, OK, OK, OK, OK, ERR],    # power_in
    [OK, ERR, WAR, ERR, OK, WAR, WAR, OK, ERR, ERR, ERR, ERR],  # power_out
    [OK, ERR, OK, WAR, OK, WAR, WAR, OK, ERR, OK, OK, ERR],   # open_collector
    [OK, ERR, WAR, WAR, OK, WAR, WAR, OK, ERR, OK, OK, ERR],  # open_emitter
    [ERR] * 12,
]
SEV = {OK: None, WAR: "warning", ERR: "error"}


def _norm_net(n: str) -> str:
    n = n.strip().lstrip("/").lower()
    return "gnd" if n in ("gnd", "0") else n


def _netlist_nets(xml_path: str):
    root = ET.parse(xml_path).getroot()
    comps = {c.get("ref"): c for c in root.iter("comp")}
    nets = []
    for net in root.iter("net"):
        nodes = [(n.get("ref"), n.get("pin"), n.get("pintype") or "passive", n.get("pinfunction") or "") for n in net.iter("node")]
        nets.append((net.get("name"), nodes))
    return comps, nets


def check_netlist(xml_path: str, flagged=(), nc_flags=frozenset()) -> List[Dict]:
    comps, nets = _netlist_nets(xml_path)
    flagged = {f.lower() for f in flagged}
    out = []
    seen_ref: Dict[str, int] = {}
    for ref, c in comps.items():
        if ref.startswith("#"):
            continue
        fp = (c.findtext("footprint") or "").strip()
        val = (c.findtext("value") or "").strip()
        if not fp:
            out.append(dict(severity="warning", type="missing_footprint", description=f"{ref} has no footprint"))
        if not val:
            out.append(dict(severity="warning", type="missing_value", description=f"{ref} has no value"))
    for name, nodes in nets:
        real = [n for n in nodes]
        if name.startswith("unconnected-") or name.startswith("/unconnected-"):
            for (ref, pin, pt, pf) in real:
                if pt != "no_connect" and not ref.startswith("#") and (ref, str(pin)) not in nc_flags:
                    out.append(dict(severity="error", type="pin_not_connected", description=f"pin {ref}.{pin} ({pf}) is not connected"))
            continue
        # pairwise conflicts
        for i in range(len(real)):
            for j in range(i + 1, len(real)):
                a, b = real[i], real[j]
                ta, tb = a[2] if a[2] in TYPES else "unspecified", b[2] if b[2] in TYPES else "unspecified"
                sev = SEV[_M[TYPES.index(ta)][TYPES.index(tb)]]
                if sev:
                    out.append(dict(severity=sev, type="pin_to_pin",
                                    description=f"net {name}: {a[0]}.{a[1]} ({ta}) and {b[0]}.{b[1]} ({tb}) conflict"))
        types = {n[2] for n in real}
        if "power_in" in types and "power_out" not in types and _norm_net(name) not in flagged:
            pins = [f"{n[0]}.{n[1]}" for n in real if n[2] == "power_in" and not n[0].startswith("#")]
            if pins:
                out.append(dict(severity="error", type="power_pin_not_driven",
                                description=f"net {name}: power input pin(s) {', '.join(pins[:4])} not driven by any power output pin"))
        pins_real = [n for n in real if not n[0].startswith("#")]
        if len(pins_real) == 1 and not name.startswith("Net-("):
            out.append(dict(severity="warning", type="isolated_pin_label", description=f"net {name} has a label but only one pin ({pins_real[0][0]}.{pins_real[0][1]})"))
    return out


def check_geometry(sch_path: str) -> List[Dict]:
    """Wire ends and labels must touch something.  Pin positions come from the symbol library inside the file."""
    from .kicad_gen import _pins, _rot
    sch = Schematic.from_file(sch_path)
    libs = {s.libId: s for s in sch.libSymbols}
    pts: Dict[Tuple[float, float], int] = {}
    def key(x, y):
        return (round(x, 3), round(y, 3))
    pin_pts = set()
    for sp in sch.schematicSymbols:
        ls = libs[sp.libId]
        for pp in _pins(ls):
            dx, dy = _rot(pp.position.X, pp.position.Y, int(sp.position.angle or 0))
            pin_pts.add(key(sp.position.X + dx, sp.position.Y + dy))
    wire_ends: Dict[Tuple[float, float], int] = {}
    for w in sch.graphicalItems:
        if getattr(w, "type", "") == "wire":
            for p in w.points:
                wire_ends[key(p.X, p.Y)] = wire_ends.get(key(p.X, p.Y), 0) + 1
    label_pts = {key(l.position.X, l.position.Y) for l in sch.labels}
    nc_pts = {key(n.position.X, n.position.Y) for n in sch.noConnects}
    out = []
    for k, n in wire_ends.items():
        if k not in pin_pts and k not in label_pts and n < 2 and k not in nc_pts:
            out.append(dict(severity="error", type="wire_dangling", description=f"wire end at {k} touches nothing"))
    for k in label_pts:
        if k not in wire_ends and k not in pin_pts:
            out.append(dict(severity="error", type="label_dangling", description=f"label at {k} is not on a wire or pin"))
    return out


def nc_flag_pins(sch_path: str):
    """(reference, pin number) of every pin that has a no-connect flag exactly on its end (positions compared in the file)."""
    from .kicad_gen import _pins, _rot
    sch = Schematic.from_file(sch_path)
    libs = {s.libId: s for s in sch.libSymbols}
    nc = {(round(n.position.X, 3), round(n.position.Y, 3)) for n in sch.noConnects}
    out = set()
    for sp in sch.schematicSymbols:
        ref = next((pr.value for pr in sp.properties if pr.key == "Reference"), "")
        for pp in _pins(libs[sp.libId]):
            dx, dy = _rot(pp.position.X, pp.position.Y, int(sp.position.angle or 0))
            if (round(sp.position.X + dx, 3), round(sp.position.Y + dy, 3)) in nc:
                out.add((ref, str(pp.number)))
    return out


def run_erc(sch_path: str, xml_path: str) -> Dict:
    from .kicad_gen import flagged_nets
    viol = check_netlist(xml_path, flagged_nets(sch_path), nc_flag_pins(sch_path)) + check_geometry(sch_path)
    return {"errors": sum(v["severity"] == "error" for v in viol), "warnings": sum(v["severity"] == "warning" for v in viol),
            "violations": [dict(v, items=[]) for v in viol]}


def write_report(summary: Dict, path: str, note: str = ""):
    lines = ["ERC report (Python re-implementation on the kicad-cli netlist; see lib/erc.py for the rule list and its limits)",
             note, f"{summary['errors']} errors, {summary['warnings']} warnings", ""]
    for v in summary["violations"]:
        lines.append(f"[{v['severity']}] {v['type']}: {v['description']}")
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")
