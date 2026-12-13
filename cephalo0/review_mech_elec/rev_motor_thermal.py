"""Two-node winding temperature of the RO80-class motor at hover (reviewer re-run of body2 section 5 with the vendor winding resistance).
Constants of body2 [repo body2/cephalo0-body2.md]: stator C1 86 J/K, sleeve+mast C2 106 J/K, R12 0.25 K/W, R2a 4 K/W (all assumed there).
Copper loss scales with winding temperature (copper +0.393 %/K, [recall]).  Hover length 164 s (body3) or 184 s.
Run: python3 rev_motor_thermal.py"""
import numpy as np
C1, C2, R2A = 86.0, 106.0, 4.0
def run(P25, R12=0.25, t_end=164.0, Ta=25.0, tc=0.00393, dt=0.05):
    T1 = T2 = Ta; t = 0; out = {}
    while t < t_end:
        P = P25 * (1 + tc * (T1 - 25.0))
        q12 = (T1 - T2) / R12
        T1 += dt * (P - q12) / C1
        T2 += dt * (q12 - (T2 - Ta) / R2A) / C2
        t += dt
        if T1 >= 130 and "t130" not in out: out["t130"] = t
    out["T_end"] = T1
    return out
for label, P25 in (("design copper 80 W cold (R_ph 42.5 mohm, body2) - constant, no temperature rise", None),
                   ("design 80 W at 25 C, with temperature feedback", 80.0),
                   ("vendor R_LL 120 mohm, Kt 0.087: 89 W at 25 C", 89.3),
                   ("vendor R_LL 120 mohm, Kt 0.0788: 109 W at 25 C", 108.8)):
    if P25 is None:
        o = run(80.0, tc=0.0)
    else:
        o = run(P25)
    print(f"{label:78s}: winding at 164 s {o['T_end']:6.1f} C" + (f", 130 C reached at {o['t130']:.0f} s" if 't130' in o else ""))
for R12 in (0.25, 0.5, 1.0, 2.0):
    o = run(89.3, R12=R12)
    print(f"  vendor 89 W, R12 {R12} K/W: {o['T_end']:.0f} C" + (f", 130 C at {o['t130']:.0f} s" if 't130' in o else ""))
