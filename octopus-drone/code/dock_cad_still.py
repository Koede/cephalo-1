"""Close CAD view of the docked joint without mantles and arms: python3 dock_cad_still.py -> scabbard_dock_cad.png"""
import sys
import numpy as np
from PIL import ImageDraw
import scabbard as S, mesh3d as M3, dock_video as V

V.PARTS = P = V.Parts()
RB = V.rotz(np.pi / 4) @ V.RX; pB = np.array([0, 0, -S.GAP * 1e-3])
sc = M3.Scene()
base = np.array([0, 0, 0.45])
for name, R, p in (("A", np.eye(3), base), ("B", RB, base + pB)):
    T = lambda tr: M3.xf(tr, R, p)
    sc.add(T(P.plate), V.COL["plate"], 0.5); sc.add(T(P.cage), V.COL["cage"], 0.5); sc.add(T(P.hub), V.COL["hub"])
    sc.add(T(P.pins[0]), V.COL["pin"]); sc.add(T(P.elev + np.array([0, 0, S.U_DOCK * 1e-3])), V.COL["elev"])
    zc = S.Z_H + S.follower_z(90.0); sc.add(T(P.rods + np.array([0, 0, (zc - S.Z_FOL_UP) * 1e-3])), V.COL["rod"])
    Rb = V.roty(np.pi / 2); off = np.array([S.R_S, 0, S.Z_H]) * 1e-3
    for k in range(4):
        Rk = V.rotz(np.radians(90 * k))
        sc.add(T((P.barrel @ Rb.T + off) @ Rk.T), V.COL["barrel"])
        sc.add(T(((P.blade - np.array([S.U_DOCK * 1e-3, 0, 0])) @ Rb.T + off) @ Rk.T), V.COL["blade"] if name == "A" else V.COL["bladeB"])
        sc.add(T(((P.eye - np.array([S.U_DOCK * 1e-3, 0, 0])) @ Rb.T + off) @ Rk.T), (0.85, 0.65, 0.2))
j = base + pB / 2
cam = M3.Camera(j + 0.62 * np.array([np.cos(np.radians(-68)), np.sin(np.radians(-68)), 0.22]), j, 40)
img = sc.render(cam, tile=0.1)
d = ImageDraw.Draw(img)
V.hud_head(d, "SCABBARD DOCK", "docked joint, CAD (mantles and arms hidden; cages and plates see-through)", 0.0)
f = M3.font(24)
d.rectangle([40, 880, 1880, 1050], fill=(250, 250, 252))
for i, txt in enumerate(["Drone A (top): black blades, slid 108 mm down out of their own scabbards, through their trunnions, across the 68 mm gap,",
                         "between drone B's hub lobes and 70 mm into B's guest sockets.  Drone B (underneath, inverted, turned 45 deg): white blades, the same, upward.",
                         "Red: the 8 spring latch pins in the guest-socket collars, each through a brass eyelet in a partner blade.  Hub pads touch: 4 cones in 4 dimples.",
                         "Gold: trunnion barrels, held vertical by the push rods.  Pink: elevator rings, hooked to the blade heads (they cinch the joint)."]):
    d.text((60, 892 + 38 * i), txt, fill=(30, 34, 40), font=f)
img.save("scabbard_dock_cad.png")
