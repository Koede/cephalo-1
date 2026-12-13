"""Build the BMS board outputs: python3 build.py   (writes .kicad_sch, PNG, ERC, consistency report, BOM, SPICE netlist into this folder)"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from _builder import build_outputs
from circuit import build

if __name__ == "__main__":
    circ, sections = build()
    res = build_outputs("bms", circ, sections, HERE, width=380.0, dpi=130)
    for k, v in res.items():
        print(k, v)
