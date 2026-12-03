"""Revolver tool hand (option O1 of toolhand_barrel_study, 2026-11-27): CAD solids.  (2026-12-03)

Five tool cartridges sit in a five-chamber cylinder whose axis is E = 14.46 mm off the tool axis.  The selector servo turns
the cylinder to bring one chamber onto the tool axis ("station 0"); the feed servo drives a GT2 belt carriage whose finger
sits in that cartridge's rear neck and pushes it straight up 90 mm into the barrel (a spindle on two 6704 bearings, turned
1:1 by the spin servo), then pulls it back into the same chamber.

Changes from the study sketch (see toolhand-revolver-cad.md):
  * stored cartridges are held by a fixed C-rail that sits in their rear necks (the "revolver" frame); the feed finger is the
    missing segment of that rail at station 0.  No detents, and a turning cylinder cannot shed a cartridge.
  * the work push (8 N) goes from the cartridge's rear face into the finger and the feed servo, not into spring pawls:
    pawls that must hold 8 N but let the feed pull the cartridge out against the same direction have no usable window.
  * barrel gear m1.5 z20 (PD 30, face 10) instead of m2 z12: Lewis stress at the ST3215-HS stall drops from 55 to 27 MPa.
  * the cartridge has two inward key grooves (anti-rotation) instead of outward keys: the spindle wall stays 2.3 mm thick.
  * the feed drive pulley and its servo sit at the top, beside the barrel; the bottom carries only an idler.

Frame (mm): z = tool / wrist axis, z = 0 = bottom face of the coupler rev B.7 hand base, +z away from the arm (as the study).
python3 toolhand_revolver_cad.py -> toolhand_revolver_parts.json (volumes, masses), STLs in toolhand_revolver_stl/
"""
import os, json, math
import numpy as np
import manifold3d as mf

N = 72
HERE = os.path.dirname(os.path.abspath(__file__))

# ------------------------------------------------------------------ layout parameters
P = dict(
    # cartridges (printed CF resin sleeve holding a stock 1/4 in hex tool)
    cart_r=7.5, cart_L=24.0, groove_w=3.0, groove_d=1.5, neck_r=5.0, neck_L=4.0, flange_L=2.0,
    hex_af=6.45, hex_depth=16.0, mag_r=3.1, mag_h=3.0,
    # chambers and cylinder
    n=5, pitch=17.0, ch_r=7.8, ch_wall=0.8, rib_w=2.4, rib_h=1.5, slot_w=7.0, ch_L=82.0,
    hub_r=4.5, hub_bore=2.9, spline_r=2.6, pin_r=2.0, web_t=2.0,
    z_cyl0=36.0,
    # finger / C-rail (same plane at park)
    finger_t=3.0, finger_w=5.0, finger_tip_r=5.5, finger_x1=12.5, rail_r=(20.0, 26.0), rail_gap_y=3.5,
    # carriage + guide rods + belt
    car_x=(12.5, 28.0), car_y=10.5, car_below=9.0, rod_x=24.0, rod_y=7.5, rod_r=1.5, belt_x=20.5, belt_t=1.4, belt_w=6.0,
    pulley_pd=19.10, pulley_fl=11.0, pulley_z=161.0, idler_pd=12.73, idler_fl=9.0, idler_z=12.3,
    # posts (carbon rods) and bulkhead
    post_r=2.0, post_R=26.5, post_ang=(100.0, 180.0, 260.0), bh_z=(118.5, 121.0),
    # barrel (spindle) and housing
    z_sp0=126.0, sp_bore=7.7, sp_journal=10.0, lip_r=6.3, lip_t=2.5, brg=(10.0, 13.5, 4.0),
    g_m=1.5, g_z=20, g_b=10.0, g_z0=131.0, spacer_r=11.5,
    # feed gear pair (2:1 step-up to the pulley) and servos
    fg_m=1.0, fg_z=(30, 15), fg_b=5.0,
    # servo boxes (datasheet outlines as read for the selector-cam hand BOM; shaft offsets est.)
    sts=dict(L=23.2, W=12.1, H=25.25, ear_L=32.5, ear_t=2.5, ear_h=15.0, shaft_off=6.0, spline=(2.5, 3.25)),
    st3215=dict(L=45.2, W=24.7, H=35.0, shaft_off=12.35, horn_r=10.0, horn_t=2.0),
    plate_t=3.0,
)
E = P["pitch"] / (2 * math.sin(math.pi / P["n"]))            # 14.46 mm
CX = -E                                                       # cylinder axis at (CX, 0)
Z_CYL1 = P["z_cyl0"] + P["ch_L"]                               # 118
STROKE = P["z_sp0"] - P["z_cyl0"]                              # 90
G_PD = P["g_m"] * P["g_z"]                                     # 30
G_OD = G_PD + 2 * P["g_m"]                                     # 33
SPIN_C = (0.0, -G_PD)                                          # spin servo shaft (1:1, centres = PD)
TOOLS = [  # name, bought mass g (as the study), protrusion from the cartridge mm, modelled tool radius mm
    ("bit holder + Phillips bit (Wera 893/4/1 K)", 26.0, 55.0, 5.0),
    ("1/4 in square drive (Wera 870/1) + socket", 21.0, 38.0, 6.0),
    ("mini keyless chuck 0.3-3.2 + drill", 20.0, 55.0, 6.0),
    ("magnet poker with hook / pry tip", 8.0, 40.0, 4.0),
    ("spare insert bit in a magnetic cartridge", 4.6, 22.0, 3.6),
]


# ------------------------------------------------------------------ primitives
def cyl(r, z0, z1, c=(0.0, 0.0), n=N):
    return mf.Manifold.cylinder(z1 - z0, r, r, n).translate([c[0], c[1], z0])


def ring(r0, r1, z0, z1, c=(0.0, 0.0), n=N):
    return cyl(r1, z0, z1, c, n) - cyl(r0, z0 - 1, z1 + 1, c, n)


def box(x0, x1, y0, y1, z0, z1):
    return mf.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def ycyl(r, y0, y1, x, z, n=N):
    """Cylinder along y."""
    return mf.Manifold.cylinder(y1 - y0, r, r, n).rotate([-90, 0, 0]).translate([x, y0, z])


def sector(r0, r1, a0, a1, z0, z1, c=(0.0, 0.0)):
    pts = [(r1 * math.cos(math.radians(a)), r1 * math.sin(math.radians(a))) for a in np.linspace(a0, a1, 40)]
    pts += [(r0 * math.cos(math.radians(a)), r0 * math.sin(math.radians(a))) for a in np.linspace(a1, a0, 40)]
    return mf.Manifold.extrude(mf.CrossSection([pts]), z1 - z0).translate([c[0], c[1], z0])


def hexprism(af, z0, z1):
    r = af / math.sqrt(3)
    pts = [(r * math.cos(math.radians(60 * k)), r * math.sin(math.radians(60 * k))) for k in range(6)]
    return mf.Manifold.extrude(mf.CrossSection([pts]), z1 - z0).translate([0, 0, z0])


def hull_circles(cs, z0, z1):
    """Plate = convex hull of circles (x, y, r)."""
    return mf.Manifold.batch_hull([cyl(r, z0, z1, (x, y), 48) for x, y, r in cs])


def post_xy(a):
    return CX + P["post_R"] * math.cos(math.radians(a)), P["post_R"] * math.sin(math.radians(a))


def servo_sts(shaft, z_bottom, axis="z+", along="y-"):
    """STS3032 outline: body, mounting ears and output spline.  Shaft at `shaft` (x, y) for an upright servo (axis z+),
    body running from the shaft toward `along` with the shaft shaft_off from that end's opposite face."""
    s = P["sts"]; x, y = shaft
    lo, hi = -s["shaft_off"], s["L"] - s["shaft_off"]
    if along == "y+":
        body = box(x - s["W"] / 2, x + s["W"] / 2, y + lo, y + hi, z_bottom, z_bottom + s["H"])
        ear = box(x - s["W"] / 2, x + s["W"] / 2, y + lo - (s["ear_L"] - s["L"]) / 2, y + hi + (s["ear_L"] - s["L"]) / 2,
                  z_bottom + s["ear_h"], z_bottom + s["ear_h"] + s["ear_t"])
    else:
        raise ValueError(along)
    spl = cyl(s["spline"][0], z_bottom + s["H"], z_bottom + s["H"] + s["spline"][1], (x, y), 24)
    return body + ear + spl


# ------------------------------------------------------------------ cartridge (one per tool)
def cartridge(k):
    """Local frame: body rear face at z = 0, +x = the side the finger and rail come from.  Grooves at +-y."""
    c = cyl(P["cart_r"], 0, P["cart_L"]) + cyl(P["neck_r"], -P["neck_L"], 0.01) + cyl(P["cart_r"], -P["neck_L"] - P["flange_L"], -P["neck_L"] + 0.01)
    zg = -P["neck_L"] - P["flange_L"] - 1                                         # key grooves run through body and rear flange
    c -= box(-P["groove_w"] / 2, P["groove_w"] / 2, P["cart_r"] - P["groove_d"], P["cart_r"] + 1, zg, P["cart_L"] + 1)
    c -= box(-P["groove_w"] / 2, P["groove_w"] / 2, -(P["cart_r"] + 1), -(P["cart_r"] - P["groove_d"]), zg, P["cart_L"] + 1)
    c -= hexprism(P["hex_af"], P["cart_L"] - P["hex_depth"], P["cart_L"] + 1)
    c -= cyl(P["mag_r"], P["cart_L"] - P["hex_depth"] - P["mag_h"], P["cart_L"] - P["hex_depth"] + 0.01, n=32)
    c -= cyl(3.0, -P["neck_L"] - P["flange_L"] - 1, 4.0, n=32)                     # lightening bore from the rear
    for z in (P["cart_L"] - 0.6,):                                                   # 0.6 mm lead-in chamfer at the front
        c -= ring(P["cart_r"] - 0.6, P["cart_r"] + 1, z, P["cart_L"] + 1)
    return c


def tool(k):
    name, m, L, r = TOOLS[k]
    return hexprism(6.35, P["cart_L"] - P["hex_depth"], P["cart_L"]) + cyl(r, P["cart_L"], P["cart_L"] + L, n=40)


def place_cart(m, theta=None, z=0.0):
    """Stored: theta = cylinder angle of the chamber (deg), rear face at z_cyl0 + z.  theta None = on the tool axis."""
    if theta is None:
        return m.translate([0, 0, z])
    t = math.radians(theta)
    return m.rotate([0, 0, theta]).translate([CX + E * math.cos(t), E * math.sin(t), z])


# ------------------------------------------------------------------ cylinder (turns)
def cylinder():
    z0, z1 = P["z_cyl0"], Z_CYL1
    Rc = E + P["ch_r"] + P["ch_wall"]
    parts = [cyl(P["hub_r"], 29.0, z1, (CX, 0)), cyl(P["pin_r"], z1 - 0.01, P["bh_z"][1], (CX, 0), 24)]
    for zw in (z0, (z0 + z1) / 2 - P["web_t"] / 2, z1 - P["web_t"]):            # spoke webs: hub to where neighbouring tubes merge
        for k in range(P["n"]):
            a = 72.0 * k + 36.0
            sp = box(0.0, E * math.cos(math.radians(36.0)) + 1.0, -1.6, 1.6, zw, zw + P["web_t"]).rotate([0, 0, a]).translate([CX, 0, 0])
            parts.append(sp)
    for k in range(P["n"]):
        parts.append(place_cart(cyl(P["ch_r"] + P["ch_wall"], z0, z1), 72 * k))
    m = mf.Manifold.batch_boolean(parts, mf.OpType.Add)
    cut = [cyl(P["spline_r"], 28.0, 32.5, (CX, 0), 24), cyl(P["hub_bore"], 34.0, z1 - 3, (CX, 0), 24)]
    for k in range(P["n"]):
        bore = cyl(P["ch_r"], z0 - 1, z1 + 1, n=64) + box(5.0, 40.0, -P["slot_w"] / 2, P["slot_w"] / 2, z0 - 1, z1 + 1)
        for s in (1, -1):                                                         # anti-rotation ribs stay
            lo = s * (P["ch_r"] - P["rib_h"]); bore -= box(-P["rib_w"] / 2, P["rib_w"] / 2, min(lo, s * (P["ch_r"] + 0.5)), max(lo, s * (P["ch_r"] + 0.5)), z0 - 2, z1 + 2)
        cut.append(place_cart(bore, 72 * k))
        # lightening windows in the inner half of each tube, between the webs (the cartridges ride on the outer half and the ribs)
        zm = (z0 + z1) / 2
        for za, zb in ((z0 + P["web_t"] + 2.0, zm - P["web_t"] / 2 - 2.0), (zm + P["web_t"] / 2 + 2.0, z1 - P["web_t"] - 2.0)):
            win = box(-P["ch_r"] - 3, -3.0, -4.5, 4.5, za, zb)
            cut.append(place_cart(win, 72 * k))
    return m - mf.Manifold.batch_boolean(cut, mf.OpType.Add)


# ------------------------------------------------------------------ fixed frame
def rear_plate():
    t = P["plate_t"]
    cs = [(0, 0, 21.0), (25.0, 0, 9.0), (29.0, 7.5, 3.5), (29.0, -7.5, 3.5), (CX, 23.0, 6.0), (CX, -12.0, 8.0)] + [(*post_xy(a), 5.0) for a in P["post_ang"]]
    m = hull_circles(cs, 0, t)
    for a in P["post_ang"]:                                                      # post sockets
        m += cyl(4.0, t - 0.01, t + 6.0, post_xy(a), 32)
    m -= cyl(4.6, -1, t + 1, n=32)                                               # wire hole over the hand base's centre bore (r 3.5) and turn pocket (r 4.5)
    for a in P["post_ang"]:
        m -= cyl(P["post_r"] + 0.05, 1.0, t + 7, post_xy(a), 24)
    # idler window: the idler flange runs 0.3 above the plate, the belt runs through
    m -= box(P["belt_x"] - 1.5, P["belt_x"] + 2 * P["idler_pd"] / 2 + 2.5, -4.6, 4.6, 1.0, t + 1)
    # lightening holes, through (nothing under the plate needs closing; the hand base face is flat)
    for c, r in (((-31.0, 13.0), 6.0), ((-31.0, -13.0), 6.0), ((-3.0, -15.5), 4.5), ((-19.5, -19.0), 4.0), ((-19.5, 19.0), 4.0),
                 ((10.5, -13.0), 4.0)):
        m -= cyl(r, -1, t + 1, c, 32)
    m -= mf.Manifold.batch_hull([cyl(3.0, -1, t + 1, (CX + 1.5, 2.0), 24), cyl(3.0, -1, t + 1, (CX + 1.5, 13.0), 24)])   # under the selector servo
    m += ring(9.3, 16.7, 0, t, n=96) - cyl(4.6, -1, t + 1, n=32)                 # keep the screw circle (r 13) solid at any clocking
    for x, y in hand_screws():
        m -= cyl(1.7, -1, t + 1, (x, y), 24) + mf.Manifold.cylinder(1.75, 1.6, 3.1, 24).translate([x, y, t - 1.75])   # M3 x 8 DIN 7991, flush
    return m


HAND_SCREW_R, HAND_SCREW_AZ = 13.0, (50.0, 170.0, 240.0, 355.0)   # coupler rev B.7 hand-base inserts (handmount_b.P), connector az
DELTA = 93.0                                                     # tool hand turned by DELTA about the axis; set from toolhand_revolver_coupler_fit.py


def hand_screws():
    if DELTA is None:
        return []
    return [(HAND_SCREW_R * math.cos(math.radians(a - DELTA)), HAND_SCREW_R * math.sin(math.radians(a - DELTA))) for a in HAND_SCREW_AZ]


def selector_cradle():
    """Two pillars under the selector servo's ears, standing on the rear plate."""
    s = P["sts"]; x = CX; t = P["plate_t"]
    lo, hi = -s["shaft_off"], s["L"] - s["shaft_off"]; ext = (s["ear_L"] - s["L"]) / 2
    zb = selector_z0()
    z1 = zb + s["ear_h"]
    a = box(x - s["W"] / 2, x + s["W"] / 2, lo - ext, lo - 0.3, t - 0.01, z1)
    b = box(x - s["W"] / 2, x + s["W"] / 2, hi + 0.3, hi + ext, t - 0.01, z1)
    m = a + b
    for yy in (lo - ext / 2, hi + ext / 2):
        m -= cyl(0.9, z1 - 6, z1 + 1, (x, yy), 16)                                 # M2 self-tapping into the pillar (est.)
    return m


def selector_z0():
    return P["plate_t"] + 0.5


def rail():
    """Fixed C-rail in the stored cartridges' necks; open at station 0 for the finger."""
    z0 = P["z_cyl0"] - P["neck_L"] + 0.5; z1 = z0 + P["finger_t"]
    m = ring(P["rail_r"][0], P["rail_r"][1], z0, z1, (CX, 0), 120)
    for a in P["post_ang"]:
        m += cyl(4.0, z0, z1, post_xy(a), 32)
        m -= cyl(P["post_r"] + 0.05, z0 - 1, z1 + 1, post_xy(a), 24)
    m -= box(0.0, 40.0, -P["rail_gap_y"], P["rail_gap_y"], z0 - 1, z1 + 1)          # finger slot
    m -= cyl(P["cart_r"] + 0.4, z0 - 1, z1 + 1, n=64)                              # the station-0 flange rises through here
    # 1 mm x 30 deg lead-in on both rail ends (in the neck plane, the cartridge slides from the finger onto the rail)
    for s in (1, -1):
        m -= box(0.0, 40.0, -0.01 if s > 0 else -P["rail_gap_y"] - 1.0, P["rail_gap_y"] + 1.0 if s > 0 else 0.01, z0 - 1, z0 + 0.6)
    return m


def bulkhead():
    z0, z1 = P["bh_z"]
    cs = [(CX, 0, E + P["ch_r"] + P["ch_wall"] + 0.5), (0, 0, 19.5)] + [(*post_xy(a), 4.0) for a in P["post_ang"]]
    m = hull_circles(cs, z0, z1)
    m -= cyl(P["cart_r"] + 0.6, z0 - 1, z1 + 1, n=64)                            # station 0: the cartridge passes
    m -= box(0.0, P["finger_x1"] + 0.5, -P["rail_gap_y"], P["rail_gap_y"], z0 - 1, z1 + 1)   # finger arm
    m -= box(P["finger_x1"] - 0.5, 60.0, -P["car_y"] - 1.0, P["car_y"] + 1.0, z0 - 1, z1 + 1)  # carriage + belt
    m -= cyl(P["pin_r"] + 0.15, z0 - 1, z1 + 1, (CX, 0), 24)                     # cylinder front pin
    for a in P["post_ang"]:
        m -= cyl(P["post_r"] + 0.05, z0 - 1, z1 + 1, post_xy(a), 24)
    for k in range(1, 5):                                                         # windows over the stored tools (tool tips stay behind: tool + cartridge <= 79 < 82)
        a = math.radians(72.0 * k)
        m -= cyl(4.0, z0 - 1, z1 + 1, (CX + E * math.cos(a), E * math.sin(a)), 32)
    return m


def spin_servo_place():
    """ST3215-HS: shaft down (-z) at SPIN_C, horn + barrel-drive gear under it; body runs toward +x."""
    s = P["st3215"]; x, y = SPIN_C
    zb = P["g_z0"] + P["g_b"] + 0.5 + s["horn_t"] + 0.3                         # body bottom (shaft face)
    return zb


def spin_servo():
    s = P["st3215"]; x, y = SPIN_C; zb = spin_servo_place()
    body = box(x - s["shaft_off"], x - s["shaft_off"] + s["L"], y - s["W"] / 2, y + s["W"] / 2, zb, zb + s["H"])
    horn = cyl(s["horn_r"], zb - s["horn_t"] - 0.3, zb, (x, y), 48)
    return body + horn


def housing():
    """Barrel housing: legs on the bulkhead, rear bearing seat (floating), gear chamber with a window to the spin gear,
    front bearing seat with a step (locating bearing), rod-top clamps, cheek webs and the spin-servo bracket web."""
    z0 = P["bh_z"][1]; zs = P["z_sp0"]; bi, bo, bw = P["brg"]
    zf0 = zs + 22.8                                                               # front bearing seat bottom (148.8)
    m = sector(12.0, 15.75, 80.0, 280.0, z0, zs + 0.01)                           # legs (open on +x for finger and carriage)
    m += ring(bo, 15.75, zs, zs + bw)                                             # rear seat
    m += ring(bo, 19.0, zs + bw - 0.01, zs + bw + 0.5)                            # floor of the gear chamber
    wall = ring(17.5, 19.0, zs + bw, zf0 - 0.5)
    wall -= sector(16.0, 20.0, -90 - 35, -90 + 35, zs + bw + 0.4, zf0)            # window to the spin gear
    m += wall
    for a in LUG_AZ:                                                              # lugs for 3 x M2 to the top part
        m += lug_at(a, zf0 - 3.5, zf0 - 0.5)
    for s in (1, -1):                                                             # rod-top clamps at y = +-rod_y
        m += box(15.0, P["rod_x"] + 3.0, s * P["rod_y"] - 2.0, s * P["rod_y"] + 2.0, zs, zs + 4.0)
        m -= cyl(P["rod_r"] + 0.05, zs - 1, zs + 5, (P["rod_x"], s * P["rod_y"]), 16)
    m -= cyl(bo, zs - 1, zs + bw, n=96)
    return m


LUG_AZ = (100.0, 180.0, 220.0)


def lug_at(a, z0, z1):
    c = (20.5 * math.cos(math.radians(a)), 20.5 * math.sin(math.radians(a)))
    return mf.Manifold.batch_hull([cyl(2.5, z0, z1, c, 24), cyl(2.5, z0, z1, (17.0 * math.cos(math.radians(a)), 17.0 * math.sin(math.radians(a))), 24)]) - cyl(0.8, z0 - 1, z1 + 1, c, 12)


def housing_top():
    """Upper barrel housing: step and front bearing seat (the locating bearing), webs to the feed cheeks and the spin-servo
    bracket, all one print.  Bolts to the lower housing's lugs with 3 x M2 (est.)."""
    zf0 = P["z_sp0"] + 22.8; bi, bo, bw = P["brg"]
    m = ring(12.5, 19.0, zf0 - 0.5, zf0) - sector(17.4, 20.0, -90 - 35, -90 + 35, zf0 - 1, zf0 + 1)   # step under the front bearing
    m += ring(bo, 15.75, zf0, zf0 + bw)                                           # front seat
    for a in LUG_AZ:
        m += lug_at(a, zf0 - 0.5, zf0 + 1.5)
    for y0, y1 in ((4.75, 6.75), (-6.75, -4.75)):                                 # webs to the cheeks
        m += box(15.0, 22.0, y0, y1, zf0 - 0.5, zf0 + bw)
    m += box(-8.0, 8.0, -16.5, -14.0, zf0 - 0.5, zf0 + bw)                         # web to the spin-servo bracket
    m += cheeks() + spin_bracket()
    m -= cyl(bo, zf0, zf0 + bw + 1, n=96)
    return m


def cap():
    zf1 = P["z_sp0"] + 22.8 + P["brg"][2]
    m = ring(11.0, 15.75, zf1, zf1 + 1.5)
    for a in (90.0, 210.0, 330.0):
        m -= cyl(0.8, zf1 - 1, zf1 + 2, (14.6 * math.cos(math.radians(a)), 14.6 * math.sin(math.radians(a))), 12)  # M1.6 into the seat (est.)
    return m


def cheeks():
    """Feed-drive cheeks: two plates carrying the pulley shaft; cheek B (+y) also carries the feed-servo clamp."""
    zf = P["z_sp0"] + 22.8; xp = pulley_x()
    m = box(20.0, 36.0, 4.75, 6.75, zf - 0.5, 200.0) + box(20.0, 36.0, -6.75, -4.75, zf - 0.5, 172.0)
    m -= ycyl(5.0, -10, 10, 28.0, 186.0, 32) + ycyl(3.5, -10, 10, 25.5, 172.5, 24)   # lightening
    m -= ycyl(1.55, -10, 10, xp, P["pulley_z"], 24)                              # pulley shaft
    m -= ycyl(3.05, -10, -4.75 + 0.01, xp, P["pulley_z"], 32) + ycyl(3.05, 4.75 - 0.01, 10, xp, P["pulley_z"], 32)  # MR63 bearing seats (3 x 6 x 2.5)
    # feed servo clamp: plate on the servo's +x face, tabs behind both ears, bridge to the cheek above the gear
    s = P["sts"]; fx, fz = feed_servo_c(); yb = 14.0
    zb0 = fz - s["shaft_off"]; zb1 = zb0 + s["L"]; ext = (s["ear_L"] - s["L"]) / 2
    x0, x1 = fx - s["W"] / 2, fx + s["W"] / 2
    m += box(x1 + 0.2, x1 + 2.2, yb, yb + s["H"], zb0 - ext, zb1 + ext)
    ey = yb + s["ear_h"] - 13.0                                                   # ears are 2.5 thick, ~3 mm in from the horn face (est.)
    for za, zb_ in ((zb0 - ext, zb0 - 0.2), (zb1 + 0.2, zb1 + ext)):
        m += box(x0, x1 + 2.2, ey + 2.5, ey + 5.0, za, zb_)
    m += box(x1 + 0.2, x1 + 2.2, 6.0, yb + 0.01, 197.0, 199.5)
    m += box(x1 + 0.2, 36.0, 4.75, 6.76, 197.0, 200.0)
    return m


def spin_bracket():
    s = P["st3215"]; zb = spin_servo_place(); x, y = SPIN_C
    face = y + s["W"] / 2                                                         # servo's +y face
    m = box(-12.0, 20.0, face + 0.2, face + 1.7, P["z_sp0"] + 22.3, zb + 30.0)
    return m


def pedestal():
    """Rod-bottom blocks either side of the idler, on the rear plate."""
    t = P["plate_t"]; m = None
    for s in (1, -1):
        b = box(P["rod_x"] - 3.0, P["rod_x"] + 4.5, s * 5.0 if s > 0 else -10.0, 10.0 if s > 0 else -5.0, t - 0.01, 21.0)
        b -= box(P["rod_x"] - 1.5, P["rod_x"] + 3.0, (5.0 + 1.2) if s > 0 else -10.0 + 1.2, 10.0 - 1.2 if s > 0 else -(5.0 + 1.2), t + 1.5, 13.0)   # hollow under the rod socket
        b -= cyl(P["rod_r"] + 0.05, 14.4, 22.0, (P["rod_x"], s * P["rod_y"]), 16)
        b -= ycyl(1.55, -12, 12, idler_x(), P["idler_z"], 16)
        m = b if m is None else m + b
    return m


def carriage():
    """Local: finger bottom at z = 0.  Block on the two rods, belt clamp slot, finger arm with a concave tip (r 5.5)."""
    t = P["finger_t"]
    m = box(P["car_x"][0], P["car_x"][1], -P["car_y"], P["car_y"], -P["car_below"], t)
    for s in (1, -1):
        m -= cyl(P["rod_r"] + 0.15, -P["car_below"] - 1, t + 1, (P["rod_x"], s * P["rod_y"]), 20)
    m -= box(P["belt_x"] - P["belt_t"] / 2 - 0.2, P["belt_x"] + P["belt_t"] / 2 + 0.2, -P["belt_w"] / 2 - 0.5, P["belt_w"] / 2 + 0.5, -P["car_below"] - 1, t + 1)
    m += box(P["finger_x1"] - 7.0, P["car_x"][0] + 0.01, -P["finger_w"] / 2, P["finger_w"] / 2, 0, t) - cyl(P["finger_tip_r"], -1, t + 1, n=64)
    return m


def finger_z(s):
    """Finger bottom for feed position s (0 = park, STROKE = barrel)."""
    return P["z_cyl0"] - P["neck_L"] + 0.5 + s


def pulley_x():
    return P["belt_x"] + P["pulley_pd"] / 2


def idler_x():
    return P["belt_x"] + P["idler_pd"] / 2


def feed_servo_c():
    """Feed servo shaft (x, z), along y: 22.5 mm (gear centres) from the pulley shaft, up and toward the axis."""
    c = P["fg_m"] * sum(P["fg_z"]) / 2
    a = math.radians(120.0)
    return pulley_x() + c * math.cos(a), P["pulley_z"] + c * math.sin(a)


def feed_servo():
    s = P["sts"]; fx, fz = feed_servo_c(); yb = 14.0
    zb0 = fz - s["shaft_off"]; ext = (s["ear_L"] - s["L"]) / 2
    body = box(fx - s["W"] / 2, fx + s["W"] / 2, yb, yb + s["H"], zb0, zb0 + s["L"])
    ey = yb + s["ear_h"] - 13.0
    ears = box(fx - s["W"] / 2, fx + s["W"] / 2, ey, ey + s["ear_t"], zb0 - ext, zb0 + s["L"] + ext)
    spl = ycyl(s["spline"][0], yb - s["spline"][1], yb + 0.01, fx, fz, 24)
    return body + ears + spl


def belt():
    w = P["belt_w"] / 2; t = P["belt_t"] / 2
    inner = box(P["belt_x"] - t, P["belt_x"] + t, -w, w, P["idler_z"], P["pulley_z"])
    xo0, xo1 = idler_x() + P["idler_pd"] / 2, pulley_x() + P["pulley_pd"] / 2
    outer = mf.Manifold.batch_hull([box(xo0 - t, xo0 + t, -w, w, P["idler_z"], P["idler_z"] + 0.1), box(xo1 - t, xo1 + t, -w, w, P["pulley_z"] - 0.1, P["pulley_z"])])
    return inner + outer


def pulley():
    x = pulley_x(); z = P["pulley_z"]
    m = ycyl(P["pulley_pd"] / 2 - P["belt_t"] / 2, -3.25, 3.25, x, z, 48) + ycyl(P["pulley_fl"], 3.25, 4.25, x, z, 48) + ycyl(P["pulley_fl"], -4.25, -3.25, x, z, 48)
    return m - ycyl(1.5, -5, 5, x, z, 16)


def idler():
    x = idler_x(); z = P["idler_z"]
    m = ycyl(P["idler_pd"] / 2 - P["belt_t"] / 2, -3.25, 3.25, x, z, 40) + ycyl(P["idler_fl"], 3.25, 4.25, x, z, 40) + ycyl(P["idler_fl"], -4.25, -3.25, x, z, 40)
    return m - ycyl(1.5, -5, 5, x, z, 16)


def feed_gears():
    """m1 z15 on the pulley shaft and m1 z30 on the feed servo horn, both y 7..12 (modelled to the tip circle)."""
    x = pulley_x(); z = P["pulley_z"]; fx, fz = feed_servo_c(); m = P["fg_m"]
    small = ycyl(m * (P["fg_z"][1] + 2) / 2, 7.25, 12.25, x, z, 40) - ycyl(1.5, 6, 13, x, z, 16)
    big = ycyl(m * (P["fg_z"][0] + 2) / 2, 7.25, 12.25, fx, fz, 64) + ycyl(5.0, 12.24, 13.8, fx, fz, 32)
    big -= ycyl(11.0, 8.75, 12.3, fx, fz, 64) - ycyl(5.0, 8.0, 13.0, fx, fz, 32)    # rim + web (web y 7.25..8.75)
    big -= ycyl(P["sts"]["spline"][0] + 0.1, 9.0, 14.0, fx, fz, 24)
    return small, big


def shafts():
    x = pulley_x()
    return ycyl(1.5, -8.5, 12.0, x, P["pulley_z"], 16), ycyl(1.5, -11.0, 11.0, idler_x(), P["idler_z"], 16)


def bearings_pulley():
    x = pulley_x(); z = P["pulley_z"]
    return [ycyl(3.0, -7.0, -4.5, x, z, 24) - ycyl(1.5, -8, -4, x, z, 16),
            ycyl(3.0, 4.5, 7.0, x, z, 24) - ycyl(1.5, 4, 8, x, z, 16)]


def rods():
    return [cyl(P["rod_r"], 14.5, P["z_sp0"] + 4.0, (P["rod_x"], s * P["rod_y"]), 16) for s in (1, -1)]


def posts():
    return [cyl(P["post_r"], 1.0, P["bh_z"][1], post_xy(a), 24) for a in P["post_ang"]]


def regulator():
    return box(6.0, 18.0, 10.0, 21.0, P["plate_t"], P["plate_t"] + 4.5)            # 12 V -> 6 V buck for the two STS3032 (est. outline)


# ------------------------------------------------------------------ barrel (spindle) and bearings
def spindle():
    zs = P["z_sp0"]; bi, bo, bw = P["brg"]; zf0 = zs + 22.8
    m = cyl(P["sp_journal"], zs, zs + bw + 1.0, n=96) + cyl(P["spacer_r"], zs + bw, P["g_z0"] + 0.01)
    m += gear_rim(0.0, 0.0) + cyl(12.6, P["g_z0"] + P["g_b"] / 2 - 1.5, P["g_z0"] + P["g_b"] / 2 + 1.5, n=96)   # barrel gear m1.5 z20 (tip circle), rim + web
    m += cyl(P["spacer_r"], P["g_z0"] + P["g_b"] - 0.01, zf0) + cyl(P["sp_journal"], zf0 - 0.01, zf0 + bw, n=96)
    z_lip = zs + P["cart_L"] + 0.3
    bore = cyl(P["sp_bore"], zs - 1, z_lip, n=64) + cyl(P["lip_r"], z_lip - 1, zf0 + bw + 1, n=64)
    for s in (1, -1):
        lo = s * (P["sp_bore"] - P["rib_h"])
        bore -= box(-P["rib_w"] / 2, P["rib_w"] / 2, min(lo, s * (P["sp_bore"] + 0.5)), max(lo, s * (P["sp_bore"] + 0.5)), zs + 1.5, z_lip + 1)
    bore += mf.Manifold.cylinder(1.5, P["sp_bore"] + 1.0, P["sp_bore"], 64).translate([0, 0, zs - 0.01])   # lead-in cone
    return m - bore


def bearings_barrel():
    zs = P["z_sp0"]; bi, bo, bw = P["brg"]; zf0 = zs + 22.8
    return [ring(bi, bo, zs, zs + bw, n=96), ring(bi, bo, zf0, zf0 + bw, n=96)]


def gear_rim(x, y):
    """m1.5 z20 rim (modelled to the tip circle), 2.0 mm under the tooth roots."""
    return ring(G_PD / 2 - 1.25 * P["g_m"] - 2.0, G_OD / 2, P["g_z0"], P["g_z0"] + P["g_b"], (x, y), 96)


def spin_gear():
    s = P["st3215"]; x, y = SPIN_C; zb = spin_servo_place(); zm = P["g_z0"] + P["g_b"] / 2
    m = gear_rim(x, y) + cyl(12.6, zm - 1.5, zm + 1.5, (x, y), 96) + cyl(6.0, zm - 1.5, zb - s["horn_t"] - 0.3, (x, y), 32)
    for a in range(0, 360, 60):                                                   # lightening holes in the web
        m -= cyl(2.2, zm - 2, zm + 2, (x + 9.3 * math.cos(math.radians(a)), y + 9.3 * math.sin(math.radians(a))), 20)
    return m


# ------------------------------------------------------------------ assembly
MATERIAL = dict(cf_resin=1.20, steel=7.85, carbon=1.55, bought=None)


def fixed_parts():
    """name -> (manifold, material, kind)"""
    sel = servo_sts((CX, 0.0), selector_z0(), along="y+")
    d = {
        "rear_plate": (rear_plate() + selector_cradle() + pedestal(), "cf_resin", "print"),
        "rail": (rail(), "cf_resin", "print"),
        "bulkhead": (bulkhead(), "cf_resin", "print"),
        "housing": (housing(), "cf_resin", "print"),
        "housing_top": (housing_top(), "cf_resin", "print"),
        "cap": (cap(), "cf_resin", "print"),
        "hw_selector_servo": (sel, None, "bought"),
        "hw_spin_servo": (spin_servo(), None, "bought"),
        "hw_feed_servo": (feed_servo(), None, "bought"),
        "hw_regulator": (regulator(), None, "bought"),
        "hw_belt": (belt(), None, "bought"),
        "hw_pulley": (pulley(), None, "bought"),
        "hw_idler": (idler(), None, "bought"),
        "hw_brg_barrel_rear": (bearings_barrel()[0], None, "bought"),
        "hw_brg_barrel_front": (bearings_barrel()[1], None, "bought"),
        "hw_brg_pulley_a": (bearings_pulley()[0], None, "bought"),
        "hw_brg_pulley_b": (bearings_pulley()[1], None, "bought"),
        "hw_shaft_pulley": (shafts()[0], "steel", "bought"),
        "hw_shaft_idler": (shafts()[1], "steel", "bought"),
    }
    sm, bg = feed_gears()
    d["feed_gear_small"] = (sm, "cf_resin", "print")
    d["feed_gear_big"] = (bg, "cf_resin", "print")
    for i, r in enumerate(rods()):                                                # rod 0 (+y) steel; rod 1 (-y) carbon, it only stops the carriage turning
        d["hw_rod_%d" % i] = (r, "steel" if i == 0 else "carbon", "bought")
    for i, r in enumerate(posts()):
        d["hw_post_%d" % i] = (r, "carbon", "bought")
    return d


_CACHE = {}


def base():
    if not _CACHE:
        _CACHE["fixed"] = fixed_parts()
        _CACHE["cyl"] = cylinder()
        _CACHE["car"] = carriage()
        _CACHE["sp"] = spindle()
        _CACHE["spin_gear"] = spin_gear()
        _CACHE["carts"] = [cartridge(k) for k in range(P["n"])]
        _CACHE["tools"] = [tool(k) for k in range(P["n"])]
    return _CACHE


def assembly(phi=0.0, sel=0, s=0.0, spin=0.0):
    """phi: cylinder turn (deg) away from the position with chamber `sel` at station 0.  s: feed position of the station-0 cartridge (only when phi
    is a multiple of 72).  spin: barrel angle (deg); the cartridge in the barrel turns with it.
    Returns name -> (manifold, group) with groups fixed / cylinder / carriage / barrel / cart<k>."""
    B = base(); out = {}
    for n, (m, mat, kind) in B["fixed"].items():
        out[n] = (m, "fixed")
    cyl_turn = phi - 72.0 * sel
    out["cylinder"] = (B["cyl"].translate([-CX, 0, 0]).rotate([0, 0, cyl_turn]).translate([CX, 0, 0]), "cylinder")
    out["carriage"] = (B["car"].translate([0, 0, finger_z(s)]), "carriage")
    out["spindle"] = (B["sp"].rotate([0, 0, spin]), "barrel")
    out["spin_gear"] = (B["spin_gear"].translate([-SPIN_C[0], -SPIN_C[1], 0]).rotate([0, 0, -spin]).translate([SPIN_C[0], SPIN_C[1], 0]), "fixed")
    for k in range(P["n"]):
        c = B["carts"][k] + B["tools"][k]
        theta = 72.0 * k + cyl_turn
        if k == sel and abs(phi % 360.0) < 1e-6 and s > 0:
            zr = P["z_cyl0"] + s
            rot = spin if s >= STROKE - 1e-6 else 0.0
            m = c.rotate([0, 0, rot]).translate([0, 0, zr])
        else:
            m = place_cart(c, theta % 360.0, P["z_cyl0"])
        out["cart%d" % k] = (m, "cart%d" % k)
    return out


def part_table():
    """Printed and bought parts with volumes and masses (CAD volume x density for printed and steel/carbon stock;
    datasheet or estimated masses for bought parts)."""
    B = base()
    bought_mass = {"hw_selector_servo": 20.0, "hw_feed_servo": 20.0, "hw_spin_servo": 68.0, "hw_regulator": 3.0,
                   "hw_belt": 2.6, "hw_pulley": 6.0, "hw_idler": 3.5, "hw_brg_barrel_rear": 5.0, "hw_brg_barrel_front": 5.0,
                   "hw_brg_pulley_a": 0.3, "hw_brg_pulley_b": 0.3}
    rows = []
    for n, (m, mat, kind) in B["fixed"].items():
        v = m.volume() / 1000.0
        mass = bought_mass.get(n, v * MATERIAL[mat] if mat else 0.0)
        rows.append(dict(part=n, kind=kind, material=mat or "bought", volume_cm3=round(v, 2), mass_g=round(mass, 2)))
    for n, m in (("cylinder", B["cyl"]), ("carriage", B["car"]), ("spindle", B["sp"]), ("spin_gear", B["spin_gear"])):
        v = m.volume() / 1000.0
        rows.append(dict(part=n, kind="print", material="cf_resin", volume_cm3=round(v, 2), mass_g=round(v * 1.20, 2)))
    for k in range(P["n"]):
        v = B["carts"][k].volume() / 1000.0
        rows.append(dict(part="cartridge%d" % k, kind="print", material="cf_resin", volume_cm3=round(v, 2), mass_g=round(v * 1.20, 2)))
        rows.append(dict(part="tool%d: %s" % (k, TOOLS[k][0]), kind="bought", material="bought", volume_cm3=0.0, mass_g=TOOLS[k][1]))
    rows.append(dict(part="magnet 6 x 3 (spare-bit cartridge)", kind="bought", material="bought", volume_cm3=0.0, mass_g=0.6))
    rows.append(dict(part="screws: 4 x M3x8 DIN 7991, M2/M1.6 servo and cap screws, set screws (est.)", kind="bought", material="bought", volume_cm3=0.0, mass_g=6.0))
    rows.append(dict(part="wiring: 3 servo leads, 12 V / GND / data from the pin board (est.)", kind="bought", material="bought", volume_cm3=0.0, mass_g=4.0))
    return rows


def export(d=os.path.join(HERE, "toolhand_revolver_stl")):
    import trimesh
    os.makedirs(d, exist_ok=True)
    B = base(); files = []
    items = [(n, m) for n, (m, mat, kind) in B["fixed"].items() if kind == "print"]
    items += [("cylinder", B["cyl"]), ("carriage", B["car"].translate([0, 0, finger_z(0)])), ("spindle", B["sp"]), ("spin_gear", B["spin_gear"])]
    items += [("cartridge_x5", B["carts"][0])]                                     # the five cartridges are the same part
    for n, m in items:
        me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :3]; F = np.asarray(me.tri_verts)
        f = os.path.join(d, n + ".stl"); trimesh.Trimesh(V, F, process=False).export(f); files.append(os.path.basename(f))
    return files


if __name__ == "__main__":
    rows = part_table()
    tot = sum(r["mass_g"] for r in rows)
    out = dict(params=P, E=E, stroke=STROKE, gear=dict(barrel=("m%.1f z%d PD %.0f b%.0f" % (P["g_m"], P["g_z"], G_PD, P["g_b"])),
               feed=("m%.0f z%d / z%d b%.0f (2:1 up)" % (P["fg_m"], P["fg_z"][0], P["fg_z"][1], P["fg_b"]))),
               parts=rows, total_mass_g=round(tot, 1), stl=export())
    json.dump(out, open(os.path.join(HERE, "toolhand_revolver_parts.json"), "w"), indent=1)
    for r in rows:
        print("%-60s %-8s %7.2f g" % (r["part"], r["kind"], r["mass_g"]))
    print("total %.1f g" % tot)
