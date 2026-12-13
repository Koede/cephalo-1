"""Generic block symbols (library Cephalo0) for parts that have no standard KiCad symbol.  Built with kiutils."""
from __future__ import annotations
import os
from kiutils.symbol import SymbolLib, Symbol, SymbolPin
from kiutils.items.common import Position, Property, Effects, Font, Stroke
from kiutils.items.syitems import SyRect
from kiutils.items.common import Fill

HERE = os.path.dirname(os.path.abspath(__file__))
SYM_LIB_PATH = os.path.join(HERE, "Cephalo0.kicad_sym")

G = 2.54


def _fx(h=1.27, hide=False):
    return Effects(font=Font(height=h, width=h), hide=hide)


def block(name: str, ref: str, left, right, top, bottom, width=15.24, desc=""):
    """left/right: list of (number, pin name, electrical type); top/bottom likewise.  Pins every 2.54 mm."""
    nl, nr = max(len(left), 1), max(len(right), 1)
    h = max(nl, nr, 2) * G + G
    w = max(width, (max(len(top), len(bottom)) + 1) * G + G)
    w = round(w / G) * G
    h = round(h / G) * G
    sym = Symbol(libraryNickname=None, entryName=name, hidePinNumbers=False, pinNames=True, inBom=True, onBoard=True)
    sym.pinNamesOffset = 1.016
    sym.properties = [
        Property("Reference", ref, 0, Position(0, round(h / 2 + 1.27, 2), 0), _fx()),
        Property("Value", name, 1, Position(0, round(-h / 2 - 1.27, 2), 0), _fx()),
        Property("Footprint", "", 2, Position(0, 0, 0), _fx(hide=True)),
        Property("Datasheet", "~", 3, Position(0, 0, 0), _fx(hide=True)),
        Property("ki_description", desc, 4, Position(0, 0, 0), _fx(hide=True)),
    ]
    g = Symbol(entryName=name, unitId=0, styleId=1)
    g.graphicItems.append(SyRect(start=Position(-w / 2, h / 2), end=Position(w / 2, -h / 2),
                                 stroke=Stroke(width=0.254, type="default"), fill=Fill(type="background")))
    p = Symbol(entryName=name, unitId=1, styleId=1)
    y0 = (len(left) - 1) * G / 2
    for i, (num, nm, et) in enumerate(left):
        p.pins.append(SymbolPin(electricalType=et, graphicalStyle="line", position=Position(-w / 2 - G, y0 - i * G, 0), length=G,
                                name=nm, number=num, nameEffects=_fx(1.0), numberEffects=_fx(1.0)))
    y0 = (len(right) - 1) * G / 2
    for i, (num, nm, et) in enumerate(right):
        p.pins.append(SymbolPin(electricalType=et, graphicalStyle="line", position=Position(w / 2 + G, y0 - i * G, 180), length=G,
                                name=nm, number=num, nameEffects=_fx(1.0), numberEffects=_fx(1.0)))
    x0 = -(len(top) - 1) * G / 2
    for i, (num, nm, et) in enumerate(top):
        p.pins.append(SymbolPin(electricalType=et, graphicalStyle="line", position=Position(x0 + i * G, h / 2 + G, 270), length=G,
                                name=nm, number=num, nameEffects=_fx(1.0), numberEffects=_fx(1.0)))
    x0 = -(len(bottom) - 1) * G / 2
    for i, (num, nm, et) in enumerate(bottom):
        p.pins.append(SymbolPin(electricalType=et, graphicalStyle="line", position=Position(x0 + i * G, -h / 2 - G, 90), length=G,
                                name=nm, number=num, nameEffects=_fx(1.0), numberEffects=_fx(1.0)))
    sym.units = [g, p]
    return sym


def custom_symbols():
    S = {}
    S["HB_GATE_DRIVER"] = block("HB_GATE_DRIVER", "U",
                                left=[("1", "HIN", "input"), ("2", "LIN", "input")],
                                right=[("3", "VB", "passive"), ("4", "HO", "output"), ("5", "VS", "passive"), ("6", "LO", "output")],
                                top=[("7", "VCC", "power_in")], bottom=[("8", "GND", "power_in")],
                                desc="generic half-bridge gate driver with bootstrap high side")
    S["CURRENT_SENSE_AMP"] = block("CURRENT_SENSE_AMP", "U",
                                   left=[("1", "IN+", "input"), ("2", "IN-", "input")], right=[("3", "OUT", "output")],
                                   top=[("4", "VCC", "power_in")], bottom=[("5", "GND", "power_in")],
                                   desc="generic current sense amplifier")
    S["LDO"] = block("LDO", "U", left=[("1", "VIN", "power_in")], right=[("3", "VOUT", "power_out")],
                     top=[], bottom=[("2", "GND", "power_in")], desc="generic LDO regulator")
    S["BUCK_SYNC"] = block("BUCK_SYNC", "U", left=[("1", "VIN", "power_in")], right=[("3", "OUT", "power_out")],
                           top=[], bottom=[("2", "GND", "power_in")], desc="generic synchronous buck module")
    for n in (4, 8, 12):
        S[f"SLIPRING{n}"] = block(f"SLIPRING{n}", "SR",
                                  left=[(f"{i}", f"IN{i}", "passive") for i in range(1, n + 1)],
                                  right=[(f"{n + i}", f"OUT{i}", "passive") for i in range(1, n + 1)],
                                  top=[], bottom=[(f"{2 * n + 1}", "GND", "passive")], desc=f"slip ring, {n} circuits")
    return S


def write_library(path: str = SYM_LIB_PATH) -> str:
    lib = SymbolLib(version="20211014", generator="kiutils")
    for s in custom_symbols().values():
        lib.symbols.append(s)
    lib.to_file(path)
    return path


if __name__ == "__main__":
    print(write_library())
