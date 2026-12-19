"""Rear block and tail clearance when the finger extends (R3b).  Rotation about the MCP axis (y), CAD sign: +deg flexes toward the palm.
python3 -I clearance_calc.py"""
import numpy as np
def rot(p, deg):
    a = np.radians(deg); x, z = p
    return (x * np.cos(a) + z * np.sin(a), -x * np.sin(a) + z * np.cos(a))
corners = {"block rear top (3.0, 21.0)": (3.0, 21.0), "tail rear bottom (3.0, 12.5)": (3.0, 12.5), "block rear at z 16 (3.0, 16.0)": (3.0, 16.0)}
# fixed hand-group solids from handexo_cad.py: plate x -95..-5, z 16..18.5; lockout servo x -22..-6, z 18.5..26.7; back of hand top z 12 at x -10..0, 13.5 at x -30 (CAD polygon)
for ext in (-10, -15, -20, -22, -25):
    out = []
    for n, p in corners.items():
        x, z = rot(p, ext)
        c_plate = (x - (-5.0)) if (16.0 <= z <= 18.5) else None
        c_servo = (x - (-6.0)) if (18.5 <= z <= 26.7) else None
        c_hand = (z - 12.0) if x <= 0 else None
        out.append("%s -> (%.1f, %.1f)%s%s%s" % (n.split(" (")[0], x, z, " plate gap %.1f" % c_plate if c_plate is not None else "", " servo gap %.1f" % c_servo if c_servo is not None else "", " hand gap %.1f" % c_hand if c_hand is not None else ""))
    print("extension %d deg: " % -ext + " | ".join(out))
