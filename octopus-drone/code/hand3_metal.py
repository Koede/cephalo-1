"""hand3 metal parts as order files: 4 root grips + lower and upper hub plates (the project's hand3_cad.py rev C solids,
unchanged), each laid flat for a metal 3D-print or CNC service.  python3 hand3_metal.py -> hand3_metal_stl/"""
import os, numpy as np
import hand3_design as H
from hand3_finger import cyl, rot, T, app, root_grip, to_trimesh, on_bed

RL = H.R_LAG; ZB = H.Z["blade"]; Zs = H.Z; FAZ = H.FINGER_AZ


def stop_posts():
    out = []
    for k in range(4):
        s = H.LAG_SIGN[k]
        for lag, y in ((0.0, s * 7.55), (s * H.SPREAD_MAX, -s * 7.55)):
            p = rot("z", FAZ[k]) @ (np.array([RL, 0, 0]) + rot("z", lag) @ np.array([-4.0, y, 0]))
            out.append(cyl(1.5, ZB - 2.5 - 0.3, ZB + 2.5, c=(p[0], p[1], 0)))
    return out


def hub_holes(m):
    m -= cyl(2.6, 80, 100)
    for a in FAZ: m -= app(cyl(H.LAG_TUBE[0] / 2 + 0.02, 80, 100, c=(RL, 0, 0)), T(rot("z", a)))
    return m


def hub_lower():
    rp = H.HUB["plate_d"] / 2
    m = cyl(rp, Zs["hub_lo"], Zs["hub_lo"] + 2.5) + cyl(7.0, Zs["motor_top"], ZB + 2.5)
    for p in stop_posts(): m += p
    return hub_holes(m)


def hub_upper():
    return hub_holes(cyl(H.HUB["plate_d"] / 2, ZB + 2.5, ZB + 5.0))


if __name__ == "__main__":
    os.makedirs("hand3_metal_stl", exist_ok=True)
    for n, m in (("root_grip_x4", root_grip()), ("hub_lower_x1", hub_lower()), ("hub_upper_x1", hub_upper())):
        m = on_bed(m); t = to_trimesh(m); t.export(f"hand3_metal_stl/hand3_{n}.stl")
        v = m.volume() / 1000
        print(f"{n:14s} watertight {t.is_watertight}  {v:.2f} cm3  AlSi10Mg/6061 {v*2.68:.1f} g  CF resin {v*1.24:.1f} g  size {np.round(t.extents,1)}")
