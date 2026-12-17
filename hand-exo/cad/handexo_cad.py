"""Pointer Half-Gauntlet (study concept C2) CAD, parametric.  Builds every solid with manifold3d.

Frame (mm): x along the index finger from the MCP axis (+ toward the fingertip, fingertip at x = FT),
y toward the thumb, z up from the index-finger centreline (back of the hand at z ~ +12).
The MCP flexion axis is the line x = 0, z = 0, along y.  Positive FLEX turns the finger toward the palm.

Hand size is an ESTIMATE for a typical adult hand (HAND dict). Change it to Forest's measurements and re-run.

python3 handexo_cad.py  ->  handexo_parts.json, stl/*.stl
"""
import os, sys, json
import numpy as np
import manifold3d as mf

HERE = os.path.dirname(os.path.abspath(__file__))
M = mf.Manifold

# ---------------------------------------------------------------- hand (estimates, to be measured)
HAND = dict(FT=94.0,                      # fingertip x
            fing_hw=(7.5, 9.0, 8.5),      # half breadth of distal / middle / proximal phalanx (y), est.
            fing_hz=(7.0, 8.0, 9.0),      # half height (z), est.
            seg=(0, 45.0, 70.0, 94.0),    # x of MCP, PIP, DIP, tip   (45/25/24 mm phalanges), est.
            hand_len=190.0, wrist_x=-110.0, wrist_hw=30.0)
FT = HAND["FT"]
ROD_LEN = 14.0

# ---------------------------------------------------------------- design parameters
P = dict(
    plate=dict(x0=-95.0, x1=-5.0, y0=-63.0, y1=16.0, z0=16.0, t=2.5),
    pad_t=4.0, pad_xs=(-94.0, -41.0), pad_len=36.0, pad_w=24.0,
    pad_ys=((-8.0, 13.0), (-63.0, -39.0)),
    splint=dict(x0=9.0, x1=60.0, wall=2.0, gap=0.6, ztop=15.5),
    cup=dict(x0=71.0, x1=100.0, wall=2.0, gap=0.8),
    mod=dict(x0=10.0, x1=80.0, hw=8.0, z0=15.5, z1=29.5),
    dove=dict(w_root=12.0, w_top=15.0, h=3.0, clr=0.3),     # dovetail: root width, top width, height, clearance
    hinge=dict(r=13.0, y_arm=(12.8, 14.6), y_boss=(15.0, 19.6), pin_r=1.5),
    bit=dict(stowed=85.0, extended=112.0, stroke=27.2, hex=4.0),
    tube=dict(af=4.04, wall=0.36, od_af=4.76, x0=37.0, x1=80.0, z=22.5),
    pod=dict(x0=-192.0, x1=-114.0, y0=-35.0, y1=-9.0, z0=16.0, z1=27.0),
)


# ---------------------------------------------------------------- helpers
def box(x0, x1, y0, y1, z0, z1):
    return M.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def cyl_x(x0, x1, cy, cz, r, seg=48):
    c = M.cylinder(x1 - x0, r, r, seg)                      # along +z
    return c.rotate((0, 90, 0)).translate((x0, cy, cz))


def cyl_y(y0, y1, cx, cz, r, seg=48):
    c = M.cylinder(y1 - y0, r, r, seg)
    return c.rotate((-90, 0, 0)).translate((cx, y0, cz))


def cyl_z(z0, z1, cx, cy, r, seg=32):
    return M.cylinder(z1 - z0, r, r, seg).translate((cx, cy, z0))


def hex_x(x0, x1, cy, cz, af):
    """hex prism along x, across-flats af, flats facing +-z"""
    r = af / np.sqrt(3.0)
    c = M.cylinder(x1 - x0, r, r, 6)
    c = c.rotate((0, 90, 0)).rotate((30.0, 0, 0))
    return c.translate((x0, cy, cz))


def union(*ms):
    out = None
    for m in ms:
        out = m if out is None else out + m
    return out


def poly_prism(pts, z0, z1):
    p = np.asarray(pts, float)
    if (p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1]).sum() < 0:     # make it counter-clockwise
        p = p[::-1]
    cs = mf.CrossSection([p])
    return M.extrude(cs, z1 - z0).translate((0, 0, z0))


def rot_y(m, deg, pivot=(0.0, 0.0, 0.0)):
    """flex the solid about the MCP axis (y axis through the pivot); +deg curls the fingertip toward the palm"""
    px, py, pz = pivot
    return m.translate((-px, -py, -pz)).rotate((0, deg, 0)).translate((px, py, pz))


def vol(m):
    return float(m.volume())


def tip_of(m):
    return m.bounding_box()


# ---------------------------------------------------------------- hand model (reference, not printed)
def hand_parts():
    h = HAND
    s0, s1, s2, s3 = h["seg"]
    hw, hz = h["fing_hw"], h["fing_hz"]
    # back-of-hand block: polygon in x-y, z from -15 to +12 (est.)
    forearm = poly_prism([(-250, -50), (-250, 12), (-110, 15), (-110, -57)], -22, 16)
    back = poly_prism([(-110, -57), (-110, 15), (-70, 20), (-30, 13.5), (-10, 11.5), (0, 11), (0, -71), (-40, -74)], -15, 12)

    def seg(xa, xb, hwid, hzz):
        return box(xa, xb, -hwid, hwid, -hzz, hzz)
    def rseg(xa, xb, cy, hwid, hzz):
        return cyl_x(xa, xb, 0.0, 0.0, 1.0, 40).scale((1, hwid, hzz)).translate((0, cy, 0))
    def finger(xa, xb, cy, hwid, hzz):
        c = cyl_x(xa, xb, 0.0, 0.0, 1.0, 40).scale((1, hwid, hzz)).translate((0, cy, 0))
        tip = M.sphere(1.0, 32).scale((hwid, hwid, hzz)).translate((xb, cy, 0))
        return c + tip
    idx = union(rseg(0, s1, 0, hw[2], hz[2]), rseg(s1, s2, 0, hw[1], hz[1]), finger(s2, s3 - hw[0], 0, hw[0], hz[0]))
    # fingertip rounding: simple chamfer by intersecting with a cylinder-ish
    mid = finger(0, 98.0 - 8.0, -22.5, 8.5, 8.5)
    ring = finger(0, 92.0 - 8.0, -44.0, 8.5, 8.0)
    little = finger(0, 76.0 - 7.0, -62.5, 7.5, 7.0)
    thumb = box(-95.0, -28.0, 17.0, 33.0, -20.0, -2.0)
    return dict(hand_back=back, forearm=forearm, hand_index=idx, hand_middle=mid, hand_ring=ring, hand_little=little, hand_thumb=thumb)


# ---------------------------------------------------------------- printed / bought parts
def dorsal_plate():
    pl = P["plate"]
    t = pl["t"]
    body = box(pl["x0"], pl["x1"], pl["y0"], pl["y1"], pl["z0"], pl["z0"] + t)
    # windows (lightening and ventilation)
    for (a, b) in [(-80, -62), (-52, -34), (-28, -12)]:
        body = body - box(a, b, -18.0, -8.0, pl["z0"] - 1, pl["z0"] + t + 1)
    # radial flange down the radial side of the knuckle to the hinge boss
    fl = box(-24.0, -14.5, 13.4, 16.0, -13.0, pl["z0"] + t)
    # hinge boss (fixed to plate): disc r13 on the radial side
    r = P["hinge"]["r"]; yb = P["hinge"]["y_boss"]
    boss = cyl_y(yb[0], yb[1], 0.0, 0.0, r)
    web = box(-24.0, 0.0, yb[0], yb[1], -13.0, pl["z0"] + t)
    bore = cyl_y(yb[0] - 1, yb[1] + 1, 0.0, 0.0, 3.0)                       # MR63ZZ seat 6 mm OD
    saddle = box(-60.0, -28.0, 14.0, 22.0, -2.0, 6.0)                       # TPU thumb-web saddle (placeholder block)
    plate = (body + fl + boss + web) - bore
    return plate


def thumb_saddle():
    return box(-62.0, -30.0, 12.0, 20.0, -1.0, 8.0) - box(-60, -32, 12.0, 14.0, -1, 8)


def pads():
    out = {}
    t = P["pad_t"]; z0 = P["plate"]["z0"] - t
    k = 0
    for x in P["pad_xs"]:
        for (ya, yb) in P["pad_ys"]:
            k += 1
            out[f"pad{k}"] = box(x, x + P["pad_len"], ya, yb, z0, P["plate"]["z0"])
    return out


def strap():
    """30 mm palm strap, loop around the hand at x -55..-25 (open ring shape in the y-z plane, under the palm)"""
    ring = box(-55.0, -25.0, -78.0, 24.0, -22.0, -19.0)
    side1 = box(-55.0, -25.0, -78.0, -75.0, -22.0, 17.0)
    side2 = box(-55.0, -25.0, 21.0, 24.0, -22.0, 0.0)
    return ring + side1 + side2


def wrist_pod():
    p = P["pod"]
    shell = box(p["x0"], p["x1"], p["y0"], p["y1"], p["z0"], p["z1"])
    cav = box(p["x0"] + 2, p["x1"] - 2, p["y0"] + 2, p["y1"] - 2, p["z0"] + 1.5, p["z1"] + 1)       # open at the top; the lid closes it
    return shell - cav


def wrist_pod_lid():
    p = P["pod"]
    return box(p["x0"] + 2.2, p["x1"] - 2.2, p["y0"] + 2.2, p["y1"] - 2.2, p["z1"] - 2.0, p["z1"])


def wrist_strap():
    # velcro band round the wrist crease region x -165..-140, wraps under the forearm
    return (box(-165.0, -140.0, -59.0, 17.5, -25.0, -22.0) + box(-165.0, -140.0, -59.0, -56.0, -25.0, 19.0)
            + box(-165.0, -140.0, 14.5, 17.5, -25.0, 17.0))


def pod_pad():
    p = P["pod"]
    return box(p["x0"], p["x1"], p["y0"], p["y1"], 15.0, p["z0"]) if p["z0"] > 15.0 else None


def cell():
    return box(-188.0, -121.0, -28.0, -16.0, 17.5, 23.6)          # BETAFPV BT2.0 300 mAh, 67.3 x 11.8 x 6.1 (looked up)


def electronics_plate():
    xiao = box(-80.0, -62.0, -47.0, -29.0, 18.5, 22.0)            # XIAO nRF52840 Sense 21 x 17.8 (est. placement)
    boost = box(-60.0, -45.0, -47.0, -34.0, 18.5, 24.0)           # U3V40F6 ~ 15 x 13
    drv = box(-60.0, -45.0, -33.0, -21.0, 18.5, 21.0)             # DRV8833 carrier ~ 15 x 11
    return dict(hw_xiao=xiao, hw_boost=boost, hw_drv=drv)


def armour_cover():
    # shell over the plate electronics, 4 mm clear above the boards
    c = box(-95.0, -25.0, -60.0, 13.0, 26.0, 29.0)
    legs = [box(-95.0, -92.0, -60.0, 13.0, 18.5, 29.0), box(-28.0, -25.0, -60.0, 13.0, 18.5, 29.0)]
    return union(c, *legs) - box(-100, -20, -50, 3, 25.5, 26.0)


def lockout_servo():
    return box(-22.0, -6.0, 3.0, 11.0, 18.5, 26.7)                # 2.2 g servo + latch pocket, est.


def hinge_arm():
    """finger-group side of the MCP hinge: radial disc r13 + bridge to the splint slider; pin through both discs"""
    r = P["hinge"]["r"]; ya = P["hinge"]["y_arm"]
    disc = cyl_y(ya[0], ya[1], 0.0, 0.0, r)
    bore = cyl_y(ya[0] - 1, ya[1] + 1, 0.0, 0.0, P["hinge"]["pin_r"] + 0.05)
    # slider block that carries the splint rail: x 2..20, y 11..14, z -6..13
    sl = box(9.0, 22.0, 12.1, 14.6, -6.0, P["splint"]["ztop"] - 2.0)
    return (disc + sl) - bore


def hinge_pin():
    """M3 screw: shank through both discs, head on the boss side (y 19.6..21.0), nut seat on the arm side"""
    return cyl_y(12.3, 19.6, 0.0, 0.0, P["hinge"]["pin_r"]) + cyl_y(19.6, 21.2, 0.0, 0.0, 2.75)


def splint():
    s = P["splint"]; h = HAND
    hwp = h["fing_hw"][2]; hzp = h["fing_hz"][2]
    iw = hwp + s["gap"] + 1.0                                     # inner half width
    ih = hzp + s["gap"]
    # U channel: floor under the finger (palm side open in front of the pad), side walls, top spine box
    wall = s["wall"]
    outer = box(s["x0"], s["x1"], -iw - wall, iw + wall, -ih - wall, s["ztop"])
    inner = box(s["x0"] - 1, s["x1"] + 1, -iw, iw, -ih, ih)
    u = outer - inner
    # open the palm-side floor except two straps (comfort and don/doff)
    u = u - box(s["x0"] + 6, s["x0"] + 20, -iw, iw, -ih - wall - 1, -ih + 0.01) - box(s["x0"] + 30, s["x0"] + 52, -iw, iw, -ih - wall - 1, -ih + 0.01)
    # dovetail seat: channel cut into the spine top; narrow at the top face, wider at the floor (retains the module rail)
    d = P["dove"]
    ch = poly_dove(s["x0"] - 1, c_x_end() + 1.0, s["ztop"], d["w_top"] + d["clr"], d["w_root"] + d["clr"], d["h"])
    c = P["cup"]
    seat_ext = box(s["x1"] - 2.0, c["x1"] - 3.0, -iw - wall, iw + wall, 8.9, s["ztop"])     # bridge from the splint over the finger to the cup, rigid
    cupshell = cup()
    u = (u + seat_ext + cupshell) - ch
    # open the palm-side walls near the base so the finger can curl into the palm without the splint hitting the knuckle pad
    u = u - box(s["x0"] - 1, s["x0"] + 14.0, -iw - wall - 1, iw + wall + 1, -ih - wall - 1, 0.5)
    seat = None
    # tendon drum guide (pulley 2:1 housing) near the MCP
    return u


def poly_dove(x0, x1, ztop, w_top, w_root, h, upside=False):
    """dovetail prism along x. Profile in y-z: root (narrow) at z = ztop - h?  For the seat: channel open at the top face:
    narrow at the top opening? A dovetail retains when the slot is WIDER at the bottom.  Here slot is wide at the bottom."""
    # slot: narrow (w_root) at the open face z = ztop, wide (w_top) at the floor z = ztop - h
    pts = [(-w_top / 2, ztop - h), (w_top / 2, ztop - h), (w_root / 2, ztop), (-w_root / 2, ztop)]
    cs = mf.CrossSection([np.asarray(pts, float)])
    pr = M.extrude(cs, x1 - x0)                                    # extruded along z, profile in xy -> map y,z
    # map extrusion axis z->x, profile x->y, profile y->z
    return pr.rotate((90, 0, 90)).translate((x0, 0, 0))


def dove_rail(x0, x1, zbase, d=None):
    """Rail hanging DOWN from the module underside (z = zbase): the slot profile itself (same slope), 0.3 mm above the slot floor.
    The slot is cut clr/2 wider per side, so the side gap is clr/2 at every height."""
    d = d or P["dove"]
    h = d["h"]
    hw_slot = lambda z: d["w_root"] / 2 + (d["w_top"] - d["w_root"]) / 2 * (zbase - z) / h
    zb = zbase - h + 0.3
    pts = [(-hw_slot(zb), zb), (hw_slot(zb), zb), (hw_slot(zbase), zbase), (-hw_slot(zbase), zbase)]
    cs = mf.CrossSection([np.asarray(pts, float)])
    pr = M.extrude(cs, x1 - x0)
    return pr.rotate((90, 0, 90)).translate((x0, 0, 0))


def pogo_pins(x, zbase, n=6, pitch=2.54):
    """6 spring contacts on the seat floor, in a row along x; pad pins on module underside"""
    out = []
    for i in range(n):
        out.append(cyl_z(zbase - 0.5, zbase + 0.3, x + i * pitch, 0.0, 0.5, 16))
    return union(*out)


def c_x_end():
    return P["cup"]["x1"]


def cup():
    c = P["cup"]; h = HAND
    hw, hz = h["fing_hw"][0], h["fing_hz"][0]
    iw = hw + c["gap"]; ih = hz + c["gap"]
    w = c["wall"]
    outer = box(c["x0"], c["x1"] - 3.0, -iw - w, iw + w, -ih - w, ih + w)
    inner = box(c["x0"] - 1, c["x1"] - 2.0, -iw, iw, -ih, ih)
    shell = outer - inner
    # petals open window on the palm side and sides (TPU petals are separate); leave the top/back frame and end wall
    shell = shell - box(c["x0"] + 5, c["x1"] - 7, -iw - w - 1, iw + w + 1, -ih, ih)     # side windows for petals
    shell = shell - box(c["x0"] + 5, c["x1"] - 7, -iw, iw, -ih - w - 1, -ih + 0.01)    # palm window for the palm petal
    # end wall contoured: wall at x1-3..x1 (250 mm2 contact target, est.)
    return shell


def petals():
    c = P["cup"]; h = HAND
    hw, hz = h["fing_hw"][0], h["fing_hz"][0]
    iw = hw + c["gap"]
    out = {}
    # three TPU petals (left, right, palm side) shown closed (touching the finger skin, 0.4 mm gap) -> modelled at CLOSED pose
    t = 1.6
    out["petal_r"] = box(c["x0"] + 5.2, c["x1"] - 10.2, hw + 0.2, hw + 0.2 + t, -hz, hz)
    out["petal_l"] = box(c["x0"] + 5.2, c["x1"] - 10.2, -hw - 0.2 - t, -hw - 0.2, -hz, hz)
    out["petal_p"] = box(c["x0"] + 5.2, c["x1"] - 10.2, -hw, hw, -hz - 0.2 - t, -hz - 0.2)
    return out


def petals_open():
    c = P["cup"]; h = HAND
    hw, hz = h["fing_hw"][0], h["fing_hz"][0]
    iw = hw + c["gap"] + c["wall"]
    t = 1.6
    return dict(petal_r=box(c["x0"] + 5, c["x1"] - 6, iw + 1.0, iw + 1.0 + t, -hz, hz),
                petal_l=box(c["x0"] + 5, c["x1"] - 6, -iw - 1.0 - t, -iw - 1.0, -hz, hz),
                petal_p=box(c["x0"] + 5, c["x1"] - 6, -hw, hw, -hz - 4.0 - t, -hz - 4.0))


def wrap_servo():
    y0 = HAND["fing_hw"][0] + P["cup"]["gap"] + P["cup"]["wall"] + 0.2
    return box(62.0, 78.0, y0, y0 + 8.0, -8.0, 8.5)                  # 2.2 g micro servo on the radial side of the cup (est. size)


def hz_cup():
    return HAND["fing_hz"][0] + P["cup"]["gap"] + P["cup"]["wall"]


def fsr():
    return cyl_x(c_end() - 0.6, c_end(), 0.0, -1.0, 4.5)


def c_end():
    return P["cup"]["x1"] - 3.0


def end_wall():
    c = P["cup"]; h = HAND
    hw, hz = h["fing_hw"][0], h["fing_hz"][0]
    return box(c["x1"] - 3.0, c["x1"], -hw - c["gap"] - c["wall"], hw + c["gap"] + c["wall"], -hz - c["gap"] - c["wall"], hz + c["gap"] + c["wall"])


def tip_pad():
    """TPU cap that fills the gap between the end wall and the fingertip dome; concave cap 0.3 mm off the skin (contact patch computed from this solid)."""
    c = P["cup"]; h = HAND; hw, hz = h["fing_hw"][0], h["fing_hz"][0]; s3 = h["seg"][3]
    blk = box(90.0, c["x1"] - 3.0, -hw - 0.3, hw + 0.3, -hz - 0.3, hz + 0.3)
    dome = M.sphere(1.0, 48).scale((hw + 0.3, hw + 0.3, hz + 0.3)).translate((s3 - hw, 0, 0))
    shaft = cyl_x(s3 - hw - 6.0, s3 - hw, 0.0, 0.0, 1.0, 40).scale((1, hw + 0.3, hz + 0.3))
    return blk - dome - shaft - fsr()


# ---------------------------------------------------------------- driver module and others
def module_shell(kind="driver"):
    m = P["mod"]; d = P["dove"]
    zb = m["z0"]
    body = box(m["x0"], m["x1"], -m["hw"], m["hw"], zb, m["z1"])
    # recess for the dovetail rail root
    rail = dove_rail(m["x0"] + 1.0, m["x1"] - 1.0, zb)
    return body + rail


def driver_module(s=0.0):
    """Driver module with the bit stowed (s = 0) or extended by s mm (0..27.2).  Returns dict of solids."""
    m = P["mod"]; b = P["bit"]; t = P["tube"]
    out = {}
    zc = t["z"]
    shell = module_shell("driver")
    px0, px1 = m["x0"] + 1.5, m["x0"] + 1.5 + 28.0
    pocket = box(px0, px1, -6.5, 6.5, zc - 5.6, m["z1"] + 1.0)                              # open at the top; lid closes it
    chan = cyl_x(m["x0"] + 29.0, m["x1"] + 1.0, 0.0, zc, 2.95)                              # sleeve-bearing bore for the hex tube (corners 2.75)
    shell = shell - pocket - chan
    out["mod_shell"] = shell
    out["mod_lid"] = box(px0, px1, -6.5, 6.5, zc + 5.6, m["z1"])
    # Pololu micro metal gearmotor HP 6 V: body 10 x 12, ~25 mm with gearbox, shaft D3 (looked up pololu.com/product/997)
    out["mod_motor"] = box(m["x0"] + 2.0, m["x0"] + 2.0 + 25.0, -6.0, 6.0, zc - 5.0, zc + 5.0)
    out["mod_motor_shaft"] = cyl_x(m["x0"] + 27.0, m["x0"] + 31.0, 0.0, zc, 1.5)
    # D-shaft to hex coupler: hex af 3.95 slides into the tube, bore takes the 3 mm shaft (set screw, not drawn)
    out["mod_coupler"] = hex_x(t["x0"] + 0.2, t["x0"] + 5.2, 0.0, zc, 3.95) - cyl_x(t["x0"], t["x0"] + 6.0, 0.0, zc, 1.5)
    tube = hex_x(t["x0"], t["x1"], 0.0, zc, t["od_af"]) - hex_x(t["x0"] - 1, t["x1"] + 1, 0.0, zc, t["af"])
    out["mod_hextube"] = tube
    # sliding H4 member: 14 mm extension rod + 28 mm H4 bit (both 4 mm hex) slide inside the tube; tip stowed x 85, extended x 112.2
    x_tip = b["stowed"] + s
    out["mod_rod"] = hex_x(x_tip - ROD_LEN - 28.0, x_tip - 28.0, 0.0, zc, b["hex"] - 0.05)
    bit = hex_x(x_tip - 28.0, x_tip, 0.0, zc, b["hex"] - 0.05)
    # thrust collar (PTFE washer + e-clip) at the tube mouth: stops the bit when stowed. Side peg D3 sits in the shuttle pocket.
    xc = t["x1"] + 0.2 + s
    collar = cyl_x(xc, xc + 2.0, 0.0, zc, 4.5)
    peg = cyl_y(0.0, 10.6, xc + 1.0, zc, 1.5)
    out["mod_bit"] = bit + collar + peg
    return out


def laser_module():
    m = P["mod"]; d = P["dove"]; zc = P["tube"]["z"]
    body = box(m["x0"] + 10.0, m["x0"] + 10.0 + 40.0, -m["hw"], m["hw"], m["z0"], m["z1"] - 4.0)
    rail = dove_rail(m["x0"] + 11.0, m["x0"] + 49.0, m["z0"])
    diode = cyl_x(m["x0"] + 20.0, m["x0"] + 52.0, 0.0, zc - 2.0, 2.5)                  # Picotronic DI650-1-3 5x12, Class 2 < 1 mW
    return dict(laser_body=body + rail, laser_diode=diode)


def tester_module():
    m = P["mod"]; zc = P["tube"]["z"]
    body = box(m["x0"] + 10.0, m["x0"] + 10.0 + 44.0, -m["hw"], m["hw"], m["z0"], m["z1"] - 3.0)
    rail = dove_rail(m["x0"] + 11.0, m["x0"] + 53.0, m["z0"])
    probe1 = cyl_x(m["x0"] + 54.0, m["x0"] + 70.0, -3.0, zc - 2.0, 0.8)
    probe2 = cyl_x(m["x0"] + 54.0, m["x0"] + 70.0, 3.0, zc - 2.0, 0.8)
    return dict(tester_body=body + rail, tester_probes=probe1 + probe2)


def seat_hardware():
    s = P["splint"]; d = P["dove"]
    return dict(hw_pogo=pogo_pins(s["x0"] + 40.0, s["ztop"] - P["dove"]["h"]))


def tendon_parts():
    """shuttle bar beside the module (y 8.4..10.6), stowed position; slides +27.2 when the finger straightens. Pawl at its rear."""
    s = P["splint"]; zc = P["tube"]["z"]
    bar = box(45.0, 84.0, 8.4, 11.9, s["ztop"], zc + 3.0) - box(79.45, 82.95, 8.3, 10.9, zc - 1.75, zc + 1.75)   # slot for the collar peg (blind pocket)
    pawl = box(40.0, 45.0, 8.4, 10.6, s["ztop"], s["ztop"] + 6.0)
    return dict(tendon_shuttle=bar, tendon_pawl=pawl)


def rocker_ring():
    ring = cyl_x(20.0, 40.0, -22.5, 0.0, 9.9) - cyl_x(19.0, 41.0, -22.5, 0.0, 8.7)        # middle finger ring (split ring ignored)
    rocker = box(24.0, 36.0, -17.0, -13.0, -10.0, -6.0)                                      # thumb rocker at the radial-palm corner
    return dict(rocker_ring=ring + rocker)


# ---------------------------------------------------------------- assembly
# groups: "hand" fixed, "plate" fixed to the hand, "finger" turns about the MCP axis with the finger
MASS_G = {}


def assembly(s=0.0, module="driver", petals_closed=True):
    A = {}                                 # name -> (solid, group, kind)

    def add(n, m, grp, kind):
        if m is not None and not m.is_empty():
            A[n] = (m, grp, kind)
    for n, m in hand_parts().items():
        add(n, m, "finger" if n == "hand_index" else "hand", "body")
    add("dorsal_plate", dorsal_plate(), "plate", "shell")
    add("thumb_saddle", thumb_saddle(), "plate", "shell")
    for n, m in pads().items():
        add(n, m, "plate", "pad")
    add("palm_strap", strap(), "plate", "pad")
    add("wrist_strap", wrist_strap(), "plate", "pad")
    add("wrist_pod", wrist_pod(), "plate", "shell")
    add("wrist_pod_lid", wrist_pod_lid(), "plate", "shell")
    add("cell", cell(), "plate", "battery")
    for n, m in electronics_plate().items():
        add(n, m, "plate", "electronics")
    add("armour_cover", armour_cover(), "plate", "shell")
    add("lockout_servo", lockout_servo(), "plate", "motor")
    add("hinge_arm", hinge_arm(), "finger", "shell")
    add("hinge_pin", hinge_pin(), "finger", "steel")
    add("splint", splint(), "finger", "shell")
    add("end_wall", end_wall(), "finger", "pad")
    add("tip_pad", tip_pad(), "finger", "pad")
    pp = petals() if petals_closed else petals_open()
    for n, m in pp.items():
        add(n, m, "finger", "pad")
    add("wrap_servo", wrap_servo(), "finger", "motor")
    add("fsr", fsr(), "finger", "electronics")
    for n, m in seat_hardware().items():
        add(n, m, "finger", "electronics")
    add("tendon_shuttle", tendon_parts()["tendon_shuttle"].translate((s, 0, 0)), "finger", "steel")   # slides with the bit; the pawl solid is not modelled yet
    for n, m in rocker_ring().items():
        add(n, m, "hand", "electronics")
    if module == "driver":
        for n, m in driver_module(s).items():
            add(n, m, "finger", "module" if n in ("mod_shell", "mod_lid") else ("motor" if "motor" in n else "tool"))
    elif module == "laser":
        for n, m in laser_module().items():
            add(n, m, "finger", "module")
    elif module == "tester":
        for n, m in tester_module().items():
            add(n, m, "finger", "module")
    return A


def posed(A, flex=0.0):
    out = {}
    for n, (m, g, k) in A.items():
        out[n] = (rot_y(m, flex) if g == "finger" and flex else m, g, k)
    return out


def build_all():
    os.makedirs(os.path.join(HERE, "stl"), exist_ok=True)
    A = assembly(0.0, "driver")
    info = {}
    import trimesh
    for n, (m, g, k) in A.items():
        me = m.to_mesh()
        V = np.asarray(me.vert_properties)[:, :3]; F = np.asarray(me.tri_verts)
        tm = trimesh.Trimesh(V, F, process=False)
        tm.export(os.path.join(HERE, "stl", n + ".stl"))
        bb = m.bounding_box()
        info[n] = dict(group=g, kind=k, volume_mm3=round(vol(m), 1), bbox=[round(float(v), 2) for v in bb])
    for mod in ("laser", "tester"):
        for n, m in (laser_module() if mod == "laser" else tester_module()).items():
            me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :3]; F = np.asarray(me.tri_verts)
            trimesh.Trimesh(V, F, process=False).export(os.path.join(HERE, "stl", n + ".stl"))
            info[n] = dict(group="finger", kind="module", volume_mm3=round(vol(m), 1), bbox=[round(float(v), 2) for v in m.bounding_box()])
    json.dump(dict(parts=info, params=P, hand=HAND), open(os.path.join(HERE, "handexo_parts.json"), "w"), indent=1, default=float)
    print(len(info), "parts")
    return A


if __name__ == "__main__":
    build_all()
