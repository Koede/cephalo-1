"""Regenerates the MJCF fragments (calls ../mjcf_gen.py).  python3 mjcf/gen.py"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import mjcf_gen as G
for g in "AB":
    for mode in ("prop", "leg"):
        G.build(g, mode, spin=(mode == "prop"), name=f"arm_{g}_{mode}")
    G.build(g, "leg", stance=True, name=f"arm_{g}_leg_stance", rotor_kg=0.86)
print("written to", os.path.join(os.path.dirname(os.path.abspath(__file__))))
