"""Circuit description framework: one Python description -> KiCad schematic, SPICE netlist, BOM.

A Circuit is a list of Parts.  A Part has a reference designator, a value, a footprint, optional real part
number (only where the part was verified, see parts_candidates.md), and a connection for every pin.  The
part TYPE (PartDef, see partdefs.py) knows its KiCad symbol, its pin numbers and its SPICE model.

Provenance rule for BOM rows: `mpn` is filled only when `mpn_verified=True`.  Otherwise the BOM row carries
the generic spec the real part must meet (field `spec`).
"""
from __future__ import annotations

import csv
import io
import json
import os
import re
from dataclasses import dataclass, field
from typing import Callable, Dict, Iterable, List, Optional, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_DIR = os.path.join(HERE, "models")

GROUND_NETS = {"GND", "0"}


def spice_value(v: str) -> str:
    """'4R7' -> '4.7', '4u7 50V' -> '4.7u', '10R 2W' -> '10', '100uF 35V' -> '100u', '1m 3W' -> '1m'."""
    tok = v.split()[0] if v.split() else v
    # design2 fix: upper-case M is MEGA in the board values ("1M" = 1 megohm, as in KiCad); SPICE reads a bare "M" as MILLI, so it must be written "Meg".
    # (The v1 copy of this function passed "1M" through: a 1 milliohm resistor.  Found in design2 on the 1 M hysteresis resistors.)
    def unit(u):
        return "Meg" if u == "M" else u
    m = re.fullmatch(r"(\d+)([RkKMmuUnpG])(\d+)", tok)
    if m:
        a, u, b = m.groups()
        return f"{a}.{b}" if u == "R" else f"{a}.{b}{unit(u)}"
    m = re.fullmatch(r"(\d+(?:\.\d+)?)([RkKMmuUnpG]?)[FHR]?", tok)
    if m:
        return m.group(1) + ("" if m.group(2) == "R" else unit(m.group(2)))
    return tok


@dataclass
class PartDef:
    key: str                              # short type name used in Circuit.add
    prefix: str                           # refdes prefix (R, C, Q, U ...)
    symbol: str                           # KiCad lib_id, e.g. "Device:R" or "Cephalo0:GATE_DRV_HB"
    pins: Dict[str, str]                  # logical pin name -> KiCad pin number
    spice_kind: str                       # 'R','C','L','D','M','X','V','I', 'none' (no SPICE element)
    spice_model: str = ""                 # .model card name or .subckt name
    spice_order: Tuple[str, ...] = ()     # logical pins in the node order of the SPICE element / subckt
    libs: Tuple[str, ...] = ()            # model files (in lib/models) needed
    footprint: str = ""
    description: str = ""
    value_is_param: bool = False          # for R/C/L: value goes after the nodes
    default_params: Dict[str, float] = field(default_factory=dict)


@dataclass
class Part:
    ref: str
    pdef: PartDef
    value: str
    nets: Dict[str, str]                  # logical pin -> net name
    footprint: str = ""
    params: Dict[str, float] = field(default_factory=dict)
    mfr: str = ""
    mpn: str = ""
    mpn_verified: bool = False
    spec: str = ""                        # generic spec the real part must meet
    pos: Optional[Tuple[float, float]] = None   # schematic position in mm (multiple of 2.54)
    rot: int = 0
    nc: Tuple[str, ...] = ()              # pins deliberately not connected
    group: str = ""
    dnp: bool = False
    tag: str = ""                         # provenance tag of the candidate MPN: [recall], [web], [datasheet <url>]; empty for a class-only part

    def spice_name(self) -> str:
        k = self.pdef.spice_kind
        if k == "none":
            return ""
        return self.ref if self.ref.upper().startswith(k) else k + self.ref


class Circuit:
    def __init__(self, name: str, title: str = "", rev: str = "A", comment: str = ""):
        self.name = name
        self.title = title or name
        self.rev = rev
        self.comment = comment
        self.parts: Dict[str, Part] = {}
        self.power_nets: List[str] = []          # nets that get a PWR_FLAG in the schematic
        self.notes: List[Tuple[float, float, str]] = []      # (x, y, text) on the schematic
        self.sections: List[Tuple[float, float, float, float, str]] = []   # (x, y, w, h, title)
        self._count: Dict[str, int] = {}

    # ---- building --------------------------------------------------------------------------
    def add(self, key: str, ref: Optional[str] = None, value: str = "", pins: Optional[Dict[str, str]] = None,
            **kw) -> Part:
        from .partdefs import PARTS
        pdef = PARTS[key]
        if ref is None:
            n = self._count.get(pdef.prefix, 0) + 1
            while f"{pdef.prefix}{n}" in self.parts:
                n += 1
            ref = f"{pdef.prefix}{n}"
        if ref in self.parts:
            raise ValueError(f"duplicate reference {ref}")
        self._count[pdef.prefix] = max(self._count.get(pdef.prefix, 0), int(re.sub(r"\D", "", ref) or 0))
        pins = dict(pins or {})
        nc = tuple(kw.pop("nc", ()))
        for p in pins:
            if p not in pdef.pins:
                raise KeyError(f"{ref} ({key}) has no pin {p}; pins are {list(pdef.pins)}")
        params = dict(pdef.default_params)
        params.update(kw.pop("params", {}))
        part = Part(ref=ref, pdef=pdef, value=str(value), nets={p: self.canon(n) for p, n in pins.items()},
                    footprint=kw.pop("footprint", pdef.footprint), params=params, nc=nc, **kw)
        self.parts[ref] = part
        return part

    @staticmethod
    def canon(net: str) -> str:
        return "GND" if net in GROUND_NETS else net

    def power(self, *nets: str):
        for n in nets:
            if n not in self.power_nets:
                self.power_nets.append(n)

    def note(self, x: float, y: float, text: str):
        self.notes.append((x, y, text))

    def section(self, x: float, y: float, w: float, h: float, title: str):
        self.sections.append((x, y, w, h, title))

    # ---- checks ----------------------------------------------------------------------------
    def check(self) -> List[str]:
        """Every pin connected or marked NC; nets with one pin reported."""
        problems = []
        net_pins: Dict[str, List[str]] = {}
        for p in self.parts.values():
            for pin in p.pdef.pins:
                if pin in p.nets:
                    net_pins.setdefault(p.nets[pin], []).append(f"{p.ref}.{pin}")
                elif pin not in p.nc:
                    problems.append(f"{p.ref}.{pin} is not connected and not marked nc")
        for n, pl in net_pins.items():
            if len(pl) < 2 and n not in self.power_nets:
                problems.append(f"net {n} has a single pin {pl[0]}")
        return problems

    def nets(self) -> Dict[str, List[Tuple[str, str]]]:
        """net -> [(ref, kicad pin number)]"""
        out: Dict[str, List[Tuple[str, str]]] = {}
        for p in self.parts.values():
            for pin, net in p.nets.items():
                out.setdefault(net, []).append((p.ref, p.pdef.pins[pin]))
        return out

    # ---- SPICE ------------------------------------------------------------------------------
    @staticmethod
    def spice_node(net: str) -> str:
        if net == "GND":
            return "0"
        return re.sub(r"[^A-Za-z0-9_]", "_", net.replace("+", "p").replace("-", "n"))

    def _fmt_params(self, d: Dict[str, float]) -> str:
        return " ".join(f"{k}={v:.6g}" if isinstance(v, (int, float)) else f"{k}={v}" for k, v in d.items())

    def spice_lines(self) -> Tuple[List[str], List[str]]:
        """returns (element lines, model files used)"""
        lines: List[str] = []
        libs: List[str] = []
        for p in self.parts.values():
            d = p.pdef
            if d.spice_kind == "none" or p.dnp:
                continue
            for lb in d.libs:
                if lb not in libs:
                    libs.append(lb)
            nodes = " ".join(self.spice_node(p.nets.get(pin, f"nc_{p.ref}_{pin}")) for pin in d.spice_order)
            name = p.spice_name()
            k = d.spice_kind
            if k in ("R", "C", "L"):
                prm = dict(p.params)
                val = str(prm.pop("SPICE_VALUE")) if "SPICE_VALUE" in prm else spice_value(p.value)   # parts whose value text is a type name (ferrite bead)
                lines.append(f"{name} {nodes} {val}" + (" " + self._fmt_params(prm) if prm else ""))
            elif k == "D":
                lines.append(f"{name} {nodes} {d.spice_model}" + (" " + self._fmt_params(p.params) if p.params else ""))
            elif k == "M":
                lines.append(f"{name} {nodes} {d.spice_model}" + (" " + self._fmt_params(p.params) if p.params else ""))
            elif k == "X":
                prm = dict(p.params)
                lines.append(f"{name} {nodes} {d.spice_model}" + (" " + self._fmt_params(prm) if prm else ""))
            else:
                raise ValueError(f"unsupported SPICE kind {k} for {p.ref}")
        return lines, libs

    def spice_netlist(self, extra: Iterable[str] = (), title: Optional[str] = None, embed_models: bool = True,
                      extra_libs: Iterable[str] = ()) -> str:
        """Full deck body: title, parts, models, then the lines in `extra` (testbench).  No .end / analysis."""
        lines, libs = self.spice_lines()
        for lb in extra_libs:
            if lb not in libs:
                libs.append(lb)
        out = [f"* {title or self.title}", f"* generated from circuit '{self.name}' by lib/circuit.py"]
        out += ["* --- circuit (one line per part, reference designators as in the KiCad schematic) ---"]
        out += lines
        out += ["* --- models ---"]
        for lb in libs:
            path = os.path.join(MODEL_DIR, lb)
            with open(path) as f:
                txt = f.read()
            if embed_models:
                out.append(f"* ---- {lb} ----")
                out += [ln.rstrip("\n") for ln in txt.splitlines()]
            else:
                out.append(f".include {path}")
        out += ["* --- testbench ---"]
        out += list(extra)
        return "\n".join(out) + "\n"

    def spice_subckt(self, name: str, ports: Iterable[str], params: str = "", model_map: Optional[Dict[str, str]] = None) -> Tuple[str, List[str]]:
        """The board as a .subckt with the given net names as ports (ground stays the global node 0).  Returns (text, model files used).
        model_map renames SPICE models (for example {'BUCKIC_AVG': 'BUCKIC_AVG'} or averaged-for-switching swaps)."""
        lines, libs = self.spice_lines()
        if model_map:
            out = []
            for ln in lines:
                tok = ln.split()
                for i, t in enumerate(tok):
                    if t in model_map:
                        tok[i] = model_map[t]
                out.append(" ".join(tok))
            lines = out
        pn = [self.spice_node(p) for p in ports]
        txt = f".subckt {name} {' '.join(pn)}" + (f" PARAMS: {params}" if params else "") + "\n" + "\n".join(lines) + f"\n.ends {name}\n"
        return txt, libs

    def parse_spice_connectivity(self, text: str) -> Dict[str, Dict[str, str]]:
        """Read element lines back from a SPICE netlist text: {spice element name: {logical pin: node}}.
        Used by the consistency check so that the comparison runs on the written file, not on the objects."""
        res = {}
        by_name = {p.spice_name().upper(): p for p in self.parts.values() if p.pdef.spice_kind != "none" and not p.dnp}
        for ln in text.splitlines():
            ln = ln.strip()
            if ln.startswith("* --- models ---"):      # design2 fix: the embedded model text can contain element names that equal a refdes (Rs1 in avionics.lib vs RS1 on a board)
                break
            if not ln or ln[0] in "*.+":
                continue
            tok = ln.split()
            nm = tok[0].upper()
            if nm in by_name:
                p = by_name[nm]
                n = len(p.pdef.spice_order)
                res[p.ref] = dict(zip(p.pdef.spice_order, tok[1:1 + n]))
        return res

    # ---- BOM --------------------------------------------------------------------------------
    BOM_COLS = ["Reference", "Qty", "Value", "Footprint", "Symbol", "Manufacturer", "Candidate MPN", "MPN tag", "MPN verified", "Spec the real part must meet", "SPICE model"]

    def bom_rows(self) -> List[List[str]]:
        groups: Dict[tuple, List[Part]] = {}
        for p in self.parts.values():
            if p.pdef.key in ("PWRFLAG",):
                continue
            key = (p.pdef.key, p.value, p.footprint, p.mpn, p.spec, p.dnp, tuple(sorted(p.params.items())))
            groups.setdefault(key, []).append(p)
        rows = []
        for key, ps in sorted(groups.items(), key=lambda kv: kv[1][0].ref):
            p = ps[0]
            refs = ",".join(sorted((q.ref for q in ps), key=lambda r: (re.sub(r"\d", "", r), int(re.sub(r"\D", "", r) or 0))))
            model = p.pdef.spice_model or ("element " + p.pdef.spice_kind if p.pdef.spice_kind != "none" else "none (connector or test point)")
            rows.append([refs, str(len(ps)), p.value + (" (DNP)" if p.dnp else ""), p.footprint, p.pdef.symbol, p.mfr, p.mpn,
                         (p.tag or "[none]") if p.mpn else "", "yes" if p.mpn_verified else "no", p.spec or p.pdef.description, model])
        return rows

    def bom_csv(self) -> str:
        buf = io.StringIO()
        w = csv.writer(buf, lineterminator="\n")
        w.writerow(self.BOM_COLS)
        w.writerows(self.bom_rows())
        return buf.getvalue()

    def to_json(self) -> str:
        return json.dumps({
            "name": self.name, "title": self.title,
            "parts": {r: {"type": p.pdef.key, "value": p.value, "footprint": p.footprint, "nets": p.nets,
                          "params": p.params, "mpn": p.mpn, "tag": p.tag, "spec": p.spec, "dnp": p.dnp}
                      for r, p in self.parts.items()},
        }, indent=1)
