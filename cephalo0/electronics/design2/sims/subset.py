"""Helpers for the design2 sims that simulate part of a board (the real parts of the board, selected by reference designator, not a hand-made copy)."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DESIGN = os.path.dirname(HERE)
sys.path.insert(0, DESIGN)
from plant import board, models_text, SOLVER_OPTIONS          # noqa: E402
from lib.circuit import Circuit                               # noqa: E402


def part_subckt(board_name, refs, name, ports, **kw):
    """The listed parts of boards/<board_name>/circuit.py as a .subckt (net names of the board are the ports).  Returns (subckt text, models text, selected parts)."""
    mod, (circ, _s) = board(board_name, **kw)
    c2 = Circuit("sub")
    missing = [r for r in refs if r not in circ.parts]
    if missing:
        raise KeyError(f"{board_name}: no such parts {missing}")
    c2.parts = {r: circ.parts[r] for r in refs}
    text, libs = c2.spice_subckt(name, ports)
    return text, models_text(list(libs)), c2.parts


def parts_on_nets(board_name, allowed, exclude=(), **kw):
    """All parts of the board whose every net is in `allowed` (a way to pick a block without typing its references)."""
    mod, (circ, _s) = board(board_name, **kw)
    out = []
    for r, p in circ.parts.items():
        if r in exclude or p.pdef.spice_kind == "none":
            continue
        if all(n in allowed for n in p.nets.values()):
            out.append(r)
    return out
