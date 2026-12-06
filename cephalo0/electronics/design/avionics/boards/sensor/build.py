"""Build the sensor board outputs: python3 build.py"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
AV = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, AV)
sys.path.insert(0, HERE)
from _builder import build_outputs
from circuit import build

if __name__ == "__main__":
    circ, sections = build()
    res = build_outputs("sensor", circ, sections, HERE, width=250.0, dpi=110)
    for k, v in res.items():
        print(k, v)
