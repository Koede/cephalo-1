"""Dorsal plate load transfer, pads, straps, wrist clearance (R3b).  mm, N, N*m, kPa.  python3 -I plate_calc.py
Tags: L looked up, C calc, G guess.  Geometry from handexo_cad.py (plate x -95..-5, pads y rows), hand numbers from hand_data.md."""
import numpy as np

# ---- twist reaction: hinge pin along y carries a vertical force F_h at y_h; pads carry the couple
y_h = 17.3                      # mm, force line of the radial hinge bearing (boss y 15.0..19.6, C from review_cad.md item 5)
y1, y2 = 2.5, -51.0             # centres of the radial (near) and ulnar (far) pad rows (C from CAD pad_ys)
for T in (0.135, 0.157, 0.196):  # N*m: 0.135 pad cap, 0.157 = 1.1 A cap, 0.196 = T_drive (study C2)
    Fh = T / (y_h / 1000)
    F1 = Fh * (y_h - y2) / (y1 - y2)         # near row
    F2 = Fh * (y1 - y_h) / (y1 - y2)         # far row (opposite sign)
    print("T %.3f N*m: hinge force %.1f N, near row %.1f N, far row %.1f N (reverses with the twist direction)" % (T, Fh, F1, F2))
print()
areas = {"CAD: 2 pads 36x21": 2 * 36 * 21, "one pad 84x21": 84 * 21, "one pad 84x21 minus 2 reliefs 14x14": 84 * 21 - 2 * 14 * 14,
         "one pad 84x26 (y -10..+16) minus 2 reliefs": 84 * 26 - 2 * 14 * 14}
for k, A in areas.items():
    print("near row %-45s %4d mm2: %.1f kPa at 0.157, %.1f kPa at 0.196 N*m" % (k, A, 11.6 / A * 1e3, 11.6 * 0.196 / 0.157 / A * 1e3))
print("area needed for 8 kPa at 0.157 N*m: %.0f mm2; for 4.3 kPa (capillary, G): %.0f mm2" % (11.6 / 8e-3, 11.6 / 4.3e-3))

# ---- strap: tension must hold the plate down against the reversed near-row load, with margin
F_up = 11.6
Ts = 1.3 * F_up            # per the whole strap (both sides share): 30 % margin (G)
R = 212.0 / (2 * np.pi)    # mm, hand circumference 212 (G, hand_data.md male p50) -> mean radius
for w in (30.0, 40.0):
    p = Ts / (R * w) * 1e3
    print("palm strap %2.0f mm wide, tension %.1f N: mean hoop pressure %.1f kPa (R %.1f mm)" % (w, Ts, p, R))
print("hook-and-loop shear 12 psi class = %.0f kPa (L: VELCRO Hook 88/Loop 1000 sell sheet via search summary; 7.3 N/cm2 min for hook 088 alone = %.0f kPa); 40 mm strap x 40 mm overlap = %.0f N capacity at 12 psi" % (82.7, 73.0, 82.7e-3 * 40 * 40))

# ---- yaw: 3 N side load at the bit tip, 112 mm from the hinge (study C2 caveat)
M_yaw = 3.0 * 0.112
print("\nyaw moment %.2f N*m from a 3 N side load at the bit tip (x 112)" % M_yaw)
for lever, name in ((45.0, "saddle at x -45 vs hinge"), (80.0, "ulnar pads at x -90")):
    Fy = M_yaw / (lever / 1000)
    print("  reacted over %.0f mm (%s): %.1f N sideways" % (lever, name, Fy))
Fy = M_yaw / 0.045
print("  saddle wedge pad on the radial face of the 2nd metacarpal 30x8 = 240 mm2: %.0f kPa (project limit 16 kPa bursts, G) -> limit tip side load to about %.1f N" % (Fy / 240 * 1e3, 16e-3 * 240 * 0.045 / 0.112))

# ---- wrist clearance: plate rear edge vs pod front face when the wrist extends (hand rotates dorsally about the wrist axis)
xw, zw = -106.0, -4.0                     # wrist axis (x from hand_data wrist crease p50, z mid-depth: G)
pl = np.array([-95.0, 18.5]) - np.array([xw, zw])      # plate rear top corner relative to the axis
for gap in (14.0, 24.0, 30.0):
    pod_front = np.array([xw - 3.0 - (gap - 11.0), 28.0 - zw])    # pod front top corner, x = plate edge - gap
    # rotate the plate corner by extension angle e about the axis and find first contact in x with the pod front face (z within pod height)
    hit = None
    for e in np.arange(0, 80, 0.5):
        a = np.radians(e)
        x = pl[0] * np.cos(a) - pl[1] * np.sin(a); z = pl[0] * np.sin(a) + pl[1] * np.cos(a)
        if x <= (-95.0 - gap) - xw and z <= 28.0 - zw + 0.01:
            hit = e; break
    print("gap %.0f mm plate edge to pod front: contact at about %s deg of wrist extension (need >= 45 deg, G)" % (gap, hit))
