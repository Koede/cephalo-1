"""Writes esc_fault_input.cir: the FAULT_N input network of the design2 ESC board (the REAL parts, selected by reference designator from boards/esc/circuit.py): pull-down R33, the BRK_N AND gate U14,
the OC_N pull-up and the BRK_N pull-down.  Run in its own process (the design2 `lib` package and the avionics `lib` package have the same name).   python3 make_esc_fault_subckt.py"""
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
D2 = os.path.dirname(HERE)
code = r'''
import sys
sys.path.insert(0, %r); sys.path.insert(0, %r)
from subset import parts_on_nets, part_subckt
refs = parts_on_nets("esc", {"FAULT_N", "OC_N", "BRK_N", "V3V3", "GND"}, avg=False, lite=False)
text, models, parts = part_subckt("esc", refs, "ESCFN", ["FAULT_N", "OC_N", "BRK_N", "V3V3"], avg=False, lite=False)
print("* refs " + " ".join(refs))
print(text)
''' % (os.path.join(D2, "sims"), D2)
out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, cwd=D2)
open(os.path.join(HERE, "esc_fault_input.cir"), "w").write(out.stdout)
print(out.stdout)
print(out.stderr[-500:])
