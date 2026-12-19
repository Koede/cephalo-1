"""Plate group of the Pointer Half-Gauntlet: conformal dorsal plate, EVA pads, hinge boss, thumb saddle, straps, wrist pod."""
from exo_core import *
import exo_core as C

PAD_T = 4.0            # EVA pad thickness under the plate
PL_T = 2.5             # plate thickness
PLATE = dict(x0=-95.0, x1=-10.5, y0=-63.0, y1=10.0)


def plate_outline():
    return rrect_cs(PLATE["x0"], PLATE["x1"], PLATE["y0"], PLATE["y1"], 6.0)


def dorsal_plate():
    cs = plate_outline()
    pl = conf_slab(cs, PAD_T, PL_T)
    # ventilation windows (also keep the mass down)
    for (a, b, c, d) in [(-80, -58, -50, -30), (-50, -28, -50, -30)]:
        pl = pl - box(a, b, c, d, -5, 60)
    # radial tab carrying the thumb saddle posts and the hinge wing
    tab = box(-60.0, -28.0, 8.0, 17.0, 14.0, 18.5)
    wing = box(-24.0, -10.5, 8.0, 23.0, 13.0, 18.5) + box(-10.5, -5.0, 11.5, 23.0, 13.0, 18.5)
    boss = hinge_boss()
    return pl + tab + wing + boss


def hinge_boss():
    """fixed side of the MCP hinge, on the plate: drum ring r14 (cord groove), web, nut boss; bore for two MR63ZZ"""
    ring = cyl_y(17.0, 20.6, 0, 0, 14.0) - (cyl_y(18.2, 19.4, 0, 0, 14.5) - cyl_y(18.2, 19.4, 0, 0, 12.8))
    core = cyl_y(20.6, 23.0, 0, 0, 14.0)
    web = box(-24.0, 0.0, 20.6, 23.0, -4.0, 18.5)           # R3a had -13; shortened so it clears the thumb web
    nutboss = cyl_y(23.0, 26.7, 0, 0, 5.5)
    b = ring + core + web + nutboss
    b = b - cyl_y(16.9, 18.0, 0, 0, 2.3) - cyl_y(18.0, 26.8, 0, 0, 3.1) - cyl_y(23.0, 24.1, 0, 0, 4.5)   # bearings go in from the outside through the open bore
    # a steel retainer ring pressed into the counterbore holds the outer rings; the screw head clamps the inner rings through the shim
    # cord anchor pocket on the drum: radial hole 45 deg behind the top
    ax, az = -13.0 * np.sin(np.radians(45)), 13.0 * np.cos(np.radians(45))
    b = b - cyl_y(18.2, 19.4, ax, az, 1.1)
    return b


def hex_pocket_y(y0, y1, af):
    r = af / np.sqrt(3.0)
    c = M.cylinder(y1 - y0, r, r, 6).rotate((-90, 0, 0)).translate((0, y0, 0))
    return c


def _near_cs():
    return (rrect_cs(-92.0, -12.0, -10.0, 9.5, 3.0)
            - CS.square((14.0, 14.0)).translate((-90.0, -10.0)) - CS.square((9.0, 9.5)).translate((-21.0, 0.0)))


def _far_cs():
    return rrect_cs(-94.0, -58.0, -63.0, -39.0, 3.0), rrect_cs(-41.0, -10.5, -63.0, -39.0, 3.0)


def _pad(cs):
    body = HM.to_manifold(C.H.body())
    return conf_slab(cs, -1.5, PAD_T + 1.30) - body


def pads():
    f1, f2 = _far_cs()
    return {"pad_near": _pad(_near_cs()), "pad_far1": _pad(f1), "pad_far2": _pad(f2)}   # the plate is subtracted in plate_group


def pad_areas():
    f1, f2 = _far_cs()
    return dict(near=_near_cs().area(), far=f1.area() + f2.area())


def thumb_saddle():
    pts = [(-58.0, 14.0), (-30.0, 14.0), (-30.0, 24.0)]
    w = poly_prism_xy(pts, -1.0, 8.0)
    posts = cyl_z(8.0, 14.0, -54.0, 14.5, 3.0) + cyl_z(8.0, 14.0, -34.0, 14.5, 3.0)
    return w + posts


def hoop(x0, x1, base_cs, t=1.5):
    ring = base_cs.offset(t, mf.JoinType.Round, 2.0, 24) - base_cs
    return M.extrude(ring, x1 - x0).rotate((90, 0, 90)).translate((x0, 0, 0))


def _body_ring_cs(x, grow=0.0):
    hw, zd, zp, yc = [float(f(x)) for f in C._bitp]
    r = HM.ring(np.array([0.0, yc, 0.0]), np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0]), hw + grow, zd + grow, zp + grow,
                e=HM.BODY_E, m=96)
    return CS([np.c_[r[:, 1], r[:, 2]]])      # (y, z) as (x, y) of the 2-D section


def _plate_poly(x, y0=-63.0, y1=10.0, n=40):
    ys = np.linspace(y0, y1, n)
    zb = skin_top(np.full(n, x), ys) + PAD_T
    bot = np.c_[ys, zb - PAD_T - 9.0]
    top = np.c_[ys, zb + PL_T]
    return CS([np.vstack([bot, top[::-1]])])


def palm_strap(x0=-92.0, x1=-62.0):
    """hook-and-loop hoop around the hand and the plate (30 wide, proximal to the thumb saddle); slit where the thumb root leaves the palm"""
    base = None
    for x in np.linspace(x0, x1, 5):
        c = _body_ring_cs(x) + _plate_poly(x)
        base = c if base is None else base + c
    ring = base.offset(1.5, mf.JoinType.Round, 2.0, 24) - base
    s = M.extrude(ring, x1 - x0).rotate((90, 0, 90)).translate((x0, 0, 0))
    thumb = HM.to_manifold(C.H.thumb())
    return s - thumb


def wrist_pod_geometry():
    xs = np.linspace(-223.0, -119.0, 12)
    top = float(max(skin_top(xs, np.full_like(xs, -22.0)))) 
    z0 = top + 4.0
    return dict(x0=-223.0, x1=-119.0, y0=-44.0, y1=0.0, z0=z0, z1=z0 + 13.0)


def wrist_pod():
    p = wrist_pod_geometry()
    shell = box(p["x0"], p["x1"], p["y0"], p["y1"], p["z0"], p["z1"])
    cav = box(p["x0"] + 2, p["x1"] - 2, p["y0"] + 2, p["y1"] - 2, p["z0"] + 1.6, p["z1"] + 1)
    shell = shell - cav
    # front top edge chamfer 8 x 30 deg, USB-C cut-out at the rear
    wedge = M.extrude(CS([np.array([[p["x1"] - 8.0, p["z1"] + 0.1], [p["x1"] + 0.1, p["z1"] + 0.1], [p["x1"] + 0.1, p["z1"] - 4.6]])]),
                      p["y1"] - p["y0"] + 2.0).rotate((90, 0, 0)).translate((0, p["y1"] + 1.0, 0))
    shell = shell - wedge
    shell = shell - box(p["x0"] - 1, p["x0"] + 3, -22.0 - 4.5, -22.0 + 4.5, p["z0"] + 3.0, p["z0"] + 6.5)   # USB-C
    pad = M.extrude(rrect_cs(p["x0"], p["x1"], p["y0"], p["y1"], 4.0), p["z0"] - 8.0).translate((0, 0, 8.0)) - HM.to_manifold(C.H.body())
    return shell, pad


def wrist_pod_lid():
    p = wrist_pod_geometry()
    return box(p["x0"] + 2.2, p["x1"] - 2.2, p["y0"] + 2.2, p["y1"] - 2.2, p["z1"] - 1.6, p["z1"])


def pod_electronics():
    p = wrist_pod_geometry()
    z = p["z0"] + 1.6
    out = {}
    out["cell"] = box(-219.0, -151.7, -19.0, -7.2, z, z + 6.1)                       # BT2.0 300 mAh 67.3 x 11.8 x 6.1
    out["cell_protect"] = box(-219.0, -184.0, -19.0, -11.0, z + 6.1, z + 8.3)       # 35 x 8 x 2.2 protection board
    out["boost"] = box(-148.0, -132.8, -19.0, -3.8, z, z + 5.6)                      # U3V40F6 15.2 x 15.2 x 5.6
    out["fuse"] = box(-130.0, -123.9, -12.0, -9.3, z, z + 2.7)                        # 0451 6.1 x 2.7
    out["charger"] = box(-219.0, -195.0, -41.0, -22.0, z, z + 7.2)                    # Adafruit 4410 24 x 19 x 7.2
    out["xiao"] = box(-192.0, -171.0, -39.5, -22.0, z, z + 3.5)                       # XIAO nRF52840 21 x 17.5
    out["drv8833"] = box(-168.0, -147.7, -35.0, -22.3, z, z + 3.0)                   # carrier 20.3 x 12.7
    out["shunt"] = box(-144.0, -136.0, -33.0, -27.0, z, z + 2.0)
    return out


def wrist_strap():
    x0, x1 = -170.0, -145.0
    base = None
    for x in (x0, (x0 + x1) / 2, x1):
        c = _body_ring_cs(x)
        base = c if base is None else base + c
    p = wrist_pod_geometry()
    base = base + CS.square((p["y1"] - p["y0"], p["z1"] - p["z0"] + 14.0)).translate((p["y0"], p["z0"] - 14.0))
    ring = base.offset(1.5, mf.JoinType.Round, 2.0, 24) - base
    return M.extrude(ring, x1 - x0).rotate((90, 0, 90)).translate((x0, 0, 0))


def plate_group():
    out = {}
    out["dorsal_plate"] = (dorsal_plate(), "plate", "shell")
    for n, m in pads().items():
        out[n] = (m - out["dorsal_plate"][0], "plate", "pad")
    out["thumb_saddle"] = (thumb_saddle(), "plate", "shell")
    out["palm_strap"] = (palm_strap(), "plate", "pad")
    shell, pad = wrist_pod()
    out["pod_shell"] = (shell, "forearm", "shell")
    out["pod_pad"] = (pad, "forearm", "pad")
    out["pod_lid"] = (wrist_pod_lid(), "forearm", "shell")
    out["wrist_strap"] = (wrist_strap(), "forearm", "pad")
    for n, m in pod_electronics().items():
        out[n] = (m, "forearm", "electronics")
    return out


if __name__ == "__main__":
    for n, (m, g, k) in plate_group().items():
        print(n, g, round(vol(m)), [round(float(v), 1) for v in m.bounding_box()])
    print(pad_areas())
