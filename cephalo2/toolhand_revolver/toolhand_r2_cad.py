"""Cephalo-2 revolver tool hand, rev R2 ("all N20"): parametric CAD (2026-12-11).

Shrinks rev 1 (toolhand_revolver_cad.py) as chosen on the shrink-study card:
  * short tools (cartridge holds the bit directly): chamber 82 -> 61 mm, stroke 90 -> 69 mm
  * selector: Pololu N20 30:1 (encoder) + printed 1-start worm (PD 8) on a printed z15 m1 wheel under the cylinder (15:1, self-locking)
  * feed: Pololu N20 100:1 + printed 16T GT2 pulley (3 mm belt) right on the shaft; the belt runs to a printed roller at the bottom
  * spin: four Pololu N20 100:1 turning a printed z42 m0.8 ring gear on the barrel through four z12 pinions (3.5:1)
  * controller: Seeed XIAO RP2040 + 3 dual drivers + hall switches (boxes only)
Same frame as rev 1: z = tool axis, z = 0 = bottom face of the coupler's hand base, cylinder axis at x = -E.  mm, g.
Gears and the worm are modelled to the tip circle (as rev 1's gears); outboard bearings are 683ZZ (3 x 7 x 3), barrel bearings 6704-2RS.
"""
import os, json, math
import numpy as np
import manifold3d as mf
from toolhand_revolver_cad import cyl, ring, box, ycyl, sector, hexprism, hull_circles, N

HERE = os.path.dirname(os.path.abspath(__file__))

# ------------------------------------------------------------------ parameters
SHORT_PROT = [34.0, 30.0, 34.0, 30.0, 22.0]                    # tool reach out of the cartridge (est.)
TOOLS = [  # name, bought mass g, protrusion mm, modelled tool radius mm
    ("bit holder + Phillips insert bit", 22.0, SHORT_PROT[0], 5.0),
    ("1/4 in square drive + socket (short)", 17.0, SHORT_PROT[1], 6.0),
    ("mini keyless chuck + drill", 18.0, SHORT_PROT[2], 6.0),
    ("magnet poker with hook / pry tip", 6.5, SHORT_PROT[3], 4.0),
    ("spare insert bit in a magnetic cartridge", 4.6, SHORT_PROT[4], 3.6),
]
P = dict(
    cart_r=7.5, cart_L=24.0, groove_w=3.0, groove_d=1.5, neck_r=5.0, neck_L=4.0, flange_L=2.0,
    hex_af=6.45, hex_depth=16.0, mag_r=3.1, mag_h=3.0,
    n=5, pitch=17.0, ch_r=7.8, ch_wall=0.8, rib_w=2.4, rib_h=1.5, slot_w=7.0, ch_L=24.0 + 34.0 + 3.0,
    hub_r=4.5, pin_r=2.0, web_t=2.0,
    z_cyl0=20.0,                                                # worm, wheel and motor (z 3..13) sit under the stored necks (bottom at z0 - 6 = 14)
    finger_t=3.0, finger_w=5.0, finger_tip_r=5.5, finger_x1=12.5, rail_r=(20.0, 22.5), rail_gap_y=3.5,
    car_x=(12.5, 28.0), car_y=11.0, car_up=14.0, rod_x=24.0, rod_y=8.2, rod_r=1.5, belt_x=20.5, belt_t=1.4, belt_w=3.0,
    pulley_pd=10.19, pulley_z_up=19.0, roller_z=9.6,
    post_r=2.0, post_R=25.5, post_ang=(100.0, 180.0, 260.0),
    sp_bore=7.7, sp_journal=10.0, lip_r=6.3, brg=(10.0, 13.5, 4.0), spacer_r=11.5,
    plate_t=3.0,
    # worm / wheel
    worm_pd=8.0, wheel_z=15, wheel_m=1.0, wheel_zc=8.0, wheel_t=5.0,
    # spin ring gear
    ring_z=42, pin_z=12, g_m=0.8, g_b=6.0,
    # N20 outline (Pololu 12 V HPCB): body 12 x 10, length 25.6 (no encoder) / 32.5 (encoder), 3 mm D shaft 9 mm long, gearbox 9 mm
    n20=dict(w=12.0, h=10.0, L=25.6, L_enc=32.5, shaft_r=1.5, shaft_L=9.0),
)
if os.environ.get("R2_OVERRIDE"):                                # study variants only (toolhand_r2_min_study.py); the default build is unchanged
    P.update(json.loads(os.environ["R2_OVERRIDE"]))
ANG = 360.0 / P["n"]                                            # chamber spacing (72 deg for 5)
E = P["pitch"] / (2 * math.sin(math.pi / P["n"]))
CX = -E
Z_CYL1 = P["z_cyl0"] + P["ch_L"]                               # 81
BH = (Z_CYL1 + 0.5, Z_CYL1 + 3.0)                              # bulkhead 81.5 .. 84
Z_SP0 = Z_CYL1 + 8.0                                           # barrel rear face 89
STROKE = Z_SP0 - P["z_cyl0"]                                   # 69
RING_PD = P["ring_z"] * P["g_m"]; RING_OD = RING_PD + 2 * P["g_m"]
PIN_PD = P["pin_z"] * P["g_m"]; PIN_OD = PIN_PD + 2 * P["g_m"]
MOTOR_R = (RING_PD + PIN_PD) / 2                               # pinion centre radius 21.6
MOTOR_ANG = tuple(P.get("motor_ang", (90.0, 150.0, 210.0, 270.0)))   # the +x side stays free for the carriage
XW = CX + (P["wheel_z"] * P["wheel_m"] + P["worm_pd"]) / 2    # worm axis x (11.5 from the cylinder axis)
ZW = P["wheel_zc"]                                             # worm and wheel mid-plane height
Y_SEL = 7.4                                                    # selector motor face (y), body toward +y
Y_FEED = -3.2                                                  # feed motor face (y), body toward -y, shaft toward +y
XP = P["belt_x"] + P["pulley_pd"] / 2                          # pulley and roller axis x
ZP = Z_SP0 + P["pulley_z_up"]                                  # pulley axis z
Z_FRONT = Z_SP0 + 27.6                                         # front barrel bearing / cage plate bottom
Z_RGEAR = (Z_SP0 + 21.2, Z_SP0 + 27.2)                         # ring gear and pinion z range
Z_TUBE_TOP = Z_SP0 + 20.6
Z_MOTOR_BOT = Z_SP0 - 4.6
Z_MOTOR_TOP = Z_MOTOR_BOT + P["n20"]["L"]                      # Z_SP0 + 21.0
LUG_AZ = (100.0, 180.0, 220.0)
PIN_STUB_TOP = Z_MOTOR_TOP + P["n20"]["shaft_L"]               # shaft tip (Z_SP0 + 30.0)


def post_xy(a):
    return CX + P["post_R"] * math.cos(math.radians(a)), P["post_R"] * math.sin(math.radians(a))


def motor_xy(a):
    return MOTOR_R * math.cos(math.radians(a)), MOTOR_R * math.sin(math.radians(a))


def rbox(a, r0, r1, t0, t1, z0, z1, c=(0.0, 0.0)):
    """Box in polar-local axes (radial r0..r1, tangential t0..t1) rotated to azimuth a about c."""
    return box(r0, r1, t0, t1, z0, z1).rotate([0, 0, a]).translate([c[0], c[1], 0])


# ------------------------------------------------------------------ cartridge, tools (as rev 1)
def cartridge(k):
    c = cyl(P["cart_r"], 0, P["cart_L"]) + cyl(P["neck_r"], -P["neck_L"], 0.01) + cyl(P["cart_r"], -P["neck_L"] - P["flange_L"], -P["neck_L"] + 0.01)
    zg = -P["neck_L"] - P["flange_L"] - 1
    c -= box(-P["groove_w"] / 2, P["groove_w"] / 2, P["cart_r"] - P["groove_d"], P["cart_r"] + 1, zg, P["cart_L"] + 1)
    c -= box(-P["groove_w"] / 2, P["groove_w"] / 2, -(P["cart_r"] + 1), -(P["cart_r"] - P["groove_d"]), zg, P["cart_L"] + 1)
    c -= hexprism(P["hex_af"], P["cart_L"] - P["hex_depth"], P["cart_L"] + 1)
    c -= cyl(P["mag_r"], P["cart_L"] - P["hex_depth"] - P["mag_h"], P["cart_L"] - P["hex_depth"] + 0.01, n=32)
    c -= cyl(3.0, -P["neck_L"] - P["flange_L"] - 1, 4.0, n=32)
    c -= ring(P["cart_r"] - 0.6, P["cart_r"] + 1, P["cart_L"] - 0.6, P["cart_L"] + 1)
    return c


def tool(k):
    name, m, L, r = TOOLS[k]
    return hexprism(6.35, P["cart_L"] - P["hex_depth"], P["cart_L"]) + cyl(r, P["cart_L"], P["cart_L"] + L, n=40)


def place_cart(m, theta=None, z=0.0):
    if theta is None:
        return m.translate([0, 0, z])
    t = math.radians(theta)
    return m.rotate([0, 0, theta]).translate([CX + E * math.cos(t), E * math.sin(t), z])


# ------------------------------------------------------------------ cylinder with its worm wheel
def cylinder():
    z0, z1 = P["z_cyl0"], Z_CYL1
    wz0, wz1 = ZW - P["wheel_t"] / 2, ZW + P["wheel_t"] / 2          # 5.5 .. 10.5
    r_tip = (P["wheel_z"] + 2) * P["wheel_m"] / 2
    parts = [cyl(P["hub_r"], wz1 - 0.01, z1, (CX, 0)), cyl(P["pin_r"], z1 - 0.01, BH[1], (CX, 0), 24)]
    parts.append(cyl(r_tip, wz0, wz1, (CX, 0), 96))                   # worm wheel z15 m1 b5 (tip circle), hub bore below
    parts.append(cyl(P["hub_r"], wz0, wz1 + 0.01, (CX, 0), 48))
    for zw in (z0, (z0 + z1) / 2 - P["web_t"] / 2, z1 - P["web_t"]):
        for k in range(P["n"]):
            a = ANG * k + ANG / 2
            sp = box(0.0, E * math.cos(math.radians(36.0)) + 1.0, -1.6, 1.6, zw, zw + P["web_t"]).rotate([0, 0, a]).translate([CX, 0, 0])
            parts.append(sp)
    for k in range(P["n"]):
        parts.append(place_cart(cyl(P["ch_r"] + P["ch_wall"], z0, z1), ANG * k))
    m = mf.Manifold.batch_boolean(parts, mf.OpType.Add)
    cut = [cyl(1.55, wz0 - 1, 40.0, (CX, 0), 24)]                     # pin bore (steel pin d3)
    for k in range(P["n"]):
        bore = cyl(P["ch_r"], z0 - 1, z1 + 1, n=64) + box(5.0, 40.0, -P["slot_w"] / 2, P["slot_w"] / 2, z0 - 1, z1 + 1)
        for s in (1, -1):
            lo = s * (P["ch_r"] - P["rib_h"]); bore -= box(-P["rib_w"] / 2, P["rib_w"] / 2, min(lo, s * (P["ch_r"] + 0.5)), max(lo, s * (P["ch_r"] + 0.5)), z0 - 2, z1 + 2)
        cut.append(place_cart(bore, ANG * k))
        zm = (z0 + z1) / 2
        for za, zb in ((z0 + P["web_t"] + 2.0, zm - P["web_t"] / 2 - 2.0), (zm + P["web_t"] / 2 + 2.0, z1 - P["web_t"] - 2.0)):
            cut.append(place_cart(box(-P["ch_r"] - 3, -3.0, -4.5, 4.5, za, zb), ANG * k))
    return m - mf.Manifold.batch_boolean(cut, mf.OpType.Add)


# ------------------------------------------------------------------ fixed frame
HAND_SCREW_R, HAND_SCREW_AZ = 13.0, (50.0, 170.0, 240.0, 355.0)
DELTA = 312.0


def hand_screws():
    return [(HAND_SCREW_R * math.cos(math.radians(a - DELTA)), HAND_SCREW_R * math.sin(math.radians(a - DELTA))) for a in HAND_SCREW_AZ]


def pedestal():
    """Rod-bottom blocks either side of the roller, on the rear plate; top at z 15.5, below the carriage's park bottom (16.5)."""
    t = P["plate_t"]; m = None
    for s in (1, -1):
        y0, y1 = (3.9, 10.6) if s > 0 else (-10.6, -3.9)
        b = box(P["rod_x"] - 3.0, P["rod_x"] + 4.6, y0, y1, t - 0.01, 15.5)
        b -= cyl(P["rod_r"] + 0.05, 7.5, 16.0, (P["rod_x"], s * P["rod_y"]), 16)
        b -= ycyl(1.55, 3.8, 6.1, XP, P["roller_z"], 16) if s > 0 else ycyl(1.55, -6.1, -3.8, XP, P["roller_z"], 16)   # blind axle seats
        m = b if m is None else m + b
    return m


def worm_tower():
    """Holds the 683ZZ at the worm's free end (nose y -8..-3 ends in a bearing y -8..-5)."""
    t = P["plate_t"]
    m = box(XW - 3.8, XW + 3.8, -10.0, -4.7, t - 0.01, ZW + 5.0)
    m -= ycyl(3.55, -8.6, -3.0, XW, ZW, 32)
    m -= ycyl(1.9, -11, -8.0, XW, ZW, 16)
    return m


def selector_cradle():
    """Side walls around the selector N20 (outer 12 x 10 + clearance 0.1), strap over it beyond the stored necks' sweep (y > 29)."""
    t = P["plate_t"]; w = P["n20"]["w"] / 2 + 0.1; h = P["n20"]["h"] / 2
    y0, y1 = 9.6, Y_SEL + P["n20"]["L_enc"]
    m = box(XW - w - 1.4, XW - w, y0, y1, t - 0.01, ZW + h) + box(XW + w, XW + w + 1.4, y0, y1, t - 0.01, ZW + h)
    for sx in (-1, 1):                                                                   # wall posts and a strap over the motor
        x0, x1 = (XW - w - 1.4, XW - w) if sx < 0 else (XW + w, XW + w + 1.4)
        m += box(x0, x1, y1 - 7.0, y1 - 4.0, ZW + h - 0.01, ZW + h + 1.4)
    m += box(XW - w - 1.4, XW + w + 1.4, y1 - 7.0, y1 - 4.0, ZW + h + 0.05, ZW + h + 1.4)
    return m


def board_pads():
    t = P["plate_t"]
    return box(-13.5, 26.5, -35.5, -16.5, t - 0.01, t + 0.6)


def rear_plate():
    t = P["plate_t"]
    cs = [(0, 0, 21.0), (26.0, 0, 9.0), (26.0, 8.5, 4.0), (26.0, -8.5, 4.0), (CX, 23.0, 6.0), (CX, -12.0, 8.0),
          (XW, Y_SEL + P["n20"]["L_enc"] - 4.0, 8.0), (-17.0, -23.0, 8.0), (0.0, -26.0, 9.5), (18.0, -26.0, 8.5)] + [(*post_xy(a), 4.2) for a in P["post_ang"]]
    m = hull_circles(cs, 0, t)
    for a in P["post_ang"]:
        m += cyl(4.0, t - 0.01, t + 6.0, post_xy(a), 32)
    m += ring(3.2, 6.0, t - 0.01, 5.2, (CX, 0), 48)                                  # thrust ring under the worm wheel
    m += pedestal() + worm_tower() + selector_cradle() + board_pads()
    m -= cyl(4.6, -1, t + 1, n=32)
    for a in P["post_ang"]:
        m -= cyl(P["post_r"] + 0.05, 1.0, t + 7, post_xy(a), 24)
    m -= box(P["belt_x"] - 1.5, XP + 8.0, -3.6, 3.6, 1.0, t + 1)                     # roller window (belt runs below the plate surface)
    m += ring(9.3, 16.7, 0, t, n=96) - cyl(4.6, -1, t + 1, n=32)
    for x, y in hand_screws():
        m -= cyl(1.7, -1, t + 1, (x, y), 24) + mf.Manifold.cylinder(1.75, 1.6, 3.1, 24).translate([x, y, t - 1.75])
    m -= box(XW - 5.8, XW + 5.8, -3.6, 3.6, t - 0.8, t + 1.0)                        # relief under the worm crest (crest bottom sat at the plate surface)
    m -= cyl(1.55, 1.0, 5.3, (CX, 0), 24)                                            # pin socket (d3 steel pin), cut last so the ring above cannot refill it
    return m


def rail():
    z0 = P["z_cyl0"] - P["neck_L"] + 0.5; z1 = z0 + P["finger_t"]
    m = ring(P["rail_r"][0], P["rail_r"][1], z0, z1, (CX, 0), 120)
    for a in P["post_ang"]:
        m += cyl(3.6, z0, z1, post_xy(a), 32)
        m -= cyl(P["post_r"] + 0.05, z0 - 1, z1 + 1, post_xy(a), 24)
    m -= box(0.0, 40.0, -P["rail_gap_y"], P["rail_gap_y"], z0 - 1, z1 + 1)
    m -= cyl(P["cart_r"] + 0.4, z0 - 1, z1 + 1, n=64)
    for s in (1, -1):
        m -= box(0.0, 40.0, -0.01 if s > 0 else -P["rail_gap_y"] - 1.0, P["rail_gap_y"] + 1.0 if s > 0 else 0.01, z0 - 1, z0 + 0.6)
    return m


def bulkhead():
    z0, z1 = BH
    cs = [(CX, 0, E + P["ch_r"] + P["ch_wall"] + 0.5), (0, 0, 19.5)] + [(*post_xy(a), 4.0) for a in P["post_ang"]] + [(*motor_xy(a), 8.6) for a in MOTOR_ANG]
    m = hull_circles(cs, z0, z1)
    m -= cyl(P["cart_r"] + 0.6, z0 - 1, z1 + 1, n=64)
    m -= box(0.0, P["finger_x1"] + 0.5, -P["rail_gap_y"], P["rail_gap_y"], z0 - 1, z1 + 1)
    m -= box(P["finger_x1"] - 0.5, 60.0, -P["car_y"] - 1.0, P["car_y"] + 1.0, z0 - 1, z1 + 1)
    m -= cyl(P["pin_r"] + 0.15, z0 - 1, z1 + 1, (CX, 0), 24)
    for a in P["post_ang"]:
        m -= cyl(P["post_r"] + 0.05, z0 - 1, z1 + 1, post_xy(a), 24)
    for k in range(1, 5):
        a = math.radians(ANG * k)
        m -= cyl(4.0, z0 - 1, z1 + 1, (CX + E * math.cos(a), E * math.sin(a)), 32)
    for a in MOTOR_ANG:                                                              # wire slot under each spin motor
        m -= rbox(a, MOTOR_R - 3.0, MOTOR_R + 3.0, -2.0, 2.0, z0 - 1, z1 + 1)
    return m


def motor_tube(a):
    """Open rectangular sleeve around a spin N20 (10 mm radial x 12 tangential, +0.1 clearance, 1.4 walls) on the bulkhead."""
    n20 = P["n20"]; hr, ht = n20["h"] / 2 + 0.1, n20["w"] / 2 + 0.1
    r0, r1, t0, t1 = MOTOR_R - hr - 1.4, MOTOR_R + hr + 1.4, -ht - 1.4, ht + 1.4
    z0, z1 = BH[1], Z_TUBE_TOP
    m = rbox(a, r0, r1, t0, t1, z0, z1)
    m -= rbox(a, MOTOR_R - hr, MOTOR_R + hr, -ht, ht, z0 - 1, z1 + 1)
    m += rbox(a, r0 - 1.0, r1 + 1.0, t0 - 1.5, t1 + 1.5, z0, z0 + 1.5) - rbox(a, MOTOR_R - hr, MOTOR_R + hr, -ht, ht, z0 - 1, z0 + 3)   # foot flange
    return m


def housing():
    """Lower barrel housing: legs on the bulkhead (open on +x), rear bearing seat, four tie webs to the spin-motor sleeves, the sleeves."""
    z0 = BH[1]; zs = Z_SP0; bi, bo, bw = P["brg"]
    m = sector(12.0, 15.75, 80.0, 280.0, z0, zs + 0.01)
    m += ring(bo, 15.75, zs, zs + bw)
    for a in MOTOR_ANG:
        m += rbox(a, 14.5, MOTOR_R - 5.2, -3.0, 3.0, zs, zs + bw)                    # tie web seat -> sleeve
        m += motor_tube(a)
    m -= cyl(bo, zs - 1, zs + bw, n=96)
    return m


def housing_top():
    """Cage top: plate over the ring gear carrying the front barrel bearing seat, four pinion-bearing seats, the rod sockets, the feed
    motor sleeve and the pulley bearing tower; four ribs down to the spin-motor sleeves."""
    zf = Z_FRONT; bi, bo, bw = P["brg"]; zt = zf + 4.0
    circ = [(0, 0, 17.0)] + [(*motor_xy(a), 8.4) for a in MOTOR_ANG] + [(P["rod_x"], P["rod_y"], 4.0)]
    m = hull_circles(circ, zf, zt)
    n20 = P["n20"]
    xa, xb = XP - n20["w"] / 2 - 0.1 - 1.4, XP + n20["w"] / 2 + 0.1 + 1.4
    m += box(xa, xb, Y_FEED - n20["L"] - 0.2, 9.8, zf, zt)                           # lobe over the feed side
    # ribs down to the sleeves (tangential edges, clear of the pinion tip circle and the ring gear)
    for a in MOTOR_ANG:
        for ts in (1, -1):
            t0, t1 = (n20["w"] / 2 + 0.1, n20["w"] / 2 + 0.1 + 1.4) if ts > 0 else (-(n20["w"] / 2 + 0.1 + 1.4), -(n20["w"] / 2 + 0.1))
            m += rbox(a, RING_OD / 2 + 0.6, MOTOR_R + n20["h"] / 2 + 1.5, t0, t1, Z_TUBE_TOP, zf + 0.01)
    # feed motor sleeve hung from the lobe by two ribs; belt-pulley bearing tower
    hw, hh = n20["w"] / 2 + 0.1, n20["h"] / 2 + 0.1
    y0, y1 = Y_FEED - n20["L"] - 0.2, Y_FEED + 0.4
    zt0, zt1 = ZP - hh - 1.4, ZP + hh + 1.4
    sl = box(XP - hw - 1.4, XP + hw + 1.4, y0, y1, zt0, zt1) - box(XP - hw, XP + hw, y0 - 1, y1 + 1, ZP - hh, ZP + hh)
    m += sl
    for sx in (-1, 1):
        x0, x1 = (XP - hw - 1.4, XP - hw) if sx < 0 else (XP + hw, XP + hw + 1.4)
        m += box(x0, x1, y0, y1, zt1 - 0.01, zf + 0.01)
    tower = box(XP - 4.2, XP + 4.2, 3.0, 6.4, ZP - 5.0, zf + 0.01) - ycyl(3.55, 2.9, 6.5, XP, ZP, 32)
    m += tower
    m += cyl(3.0, Z_SP0 + 11.0, zt0 + 0.01, (P["rod_x"], -P["rod_y"]), 24) - cyl(P["rod_r"] + 0.05, Z_SP0 + 10.9, Z_SP0 + 13.0, (P["rod_x"], -P["rod_y"]), 16)   # top socket of the short anti-rotation rod
    # holes
    m -= cyl(bo, zf - 1, zt + 1, n=96)
    for a in MOTOR_ANG:
        x, y = motor_xy(a)
        m -= cyl(3.55, zf - 0.01, zf + 3.0, (x, y), 32) + cyl(1.9, zf - 1, zt + 1, (x, y), 16)
    m -= cyl(P["rod_r"] + 0.05, zf, zt + 1, (P["rod_x"], P["rod_y"]), 16)
    return m


def cap():
    zt = Z_FRONT + 4.0
    m = ring(11.0, 15.75, zt, zt + 1.5)
    for a in (90.0, 210.0, 330.0):
        m -= cyl(0.8, zt - 1, zt + 2, (14.6 * math.cos(math.radians(a)), 14.6 * math.sin(math.radians(a))), 12)
    return m


def carriage():
    """Local: finger bottom at z = 0.  Block (x 12.5..28, y +-10.5, 14 high) on two rods, belt clamp slot, finger arm with a concave tip."""
    t = P["finger_t"]
    m = box(P["car_x"][0], P["car_x"][1], -P["car_y"], P["car_y"], 0.0, P["finger_t"]) + box(16.2, P["car_x"][1], -P["car_y"], P["car_y"], P["finger_t"] - 0.01, P["car_up"])   # the tall part stays clear of the barrel's rear seat (r 15.75)
    for s in (1, -1):
        m -= cyl(P["rod_r"] + 0.15, -1, P["car_up"] + 1, (P["rod_x"], s * P["rod_y"]), 20)
    m -= box(P["belt_x"] - P["belt_t"] / 2 - 0.2, P["belt_x"] + P["belt_t"] / 2 + 0.2, -P["belt_w"] / 2 - 0.5, P["belt_w"] / 2 + 0.5, -1, P["car_up"] + 1)
    m += box(P["finger_x1"] - 7.0, P["car_x"][0] + 0.01, -P["finger_w"] / 2, P["finger_w"] / 2, 0, t) - cyl(P["finger_tip_r"], -1, t + 1, n=64)
    return m


def finger_z(s):
    return P["z_cyl0"] - P["neck_L"] + 0.5 + s


# ------------------------------------------------------------------ drive parts
def worm():
    """1-start m1 worm (PD 8, tip OD 10): thread y -3..3, collar y 3..6.4 against the motor face, nose y -8..-3 into the 683ZZ."""
    th = ycyl(5.0, -3.0, 3.0, XW, ZW, 40) + ycyl(3.2, 2.99, Y_SEL - 0.2, XW, ZW, 32) + ycyl(P["n20"]["shaft_r"], -8.0, -2.99, XW, ZW, 16)
    return th - ycyl(P["n20"]["shaft_r"], Y_SEL - P["n20"]["shaft_L"], Y_SEL + 0.1, XW, ZW, 16)


def pulley():
    """Printed GT2 16T (PD 10.19), 3 mm belt: collar y -3..-2.4, flange, teeth y -1.6..1.6, flange, collar y 2.4..3.0."""
    r_t = 4.85; r_f = 6.7
    m = ycyl(3.2, -3.0, -2.39, XP, ZP, 32) + ycyl(r_f, -2.4, -1.6, XP, ZP, 48) + ycyl(r_t, -1.61, 1.61, XP, ZP, 48) + ycyl(r_f, 1.6, 2.4, XP, ZP, 48) + ycyl(3.2, 2.39, 3.0, XP, ZP, 32)
    return m - ycyl(P["n20"]["shaft_r"], -4, 3.5, XP, ZP, 16)


def roller():
    """Printed smooth roller at the belt's lower turn (d 8.8 + flanges), on a d3 steel axle."""
    r = 4.4; rf = 6.4; z = P["roller_z"]
    m = ycyl(r, -2.75, 2.75, XP, z, 40) + ycyl(rf, 2.0, 2.75, XP, z, 40) + ycyl(rf, -2.75, -2.0, XP, z, 40)
    return m - ycyl(1.5, -4, 4, XP, z, 16)


def belt():
    t = P["belt_t"] / 2; w = P["belt_w"] / 2; r = P["pulley_pd"] / 2
    xi, xo = P["belt_x"], XP + r
    inner = box(xi - t, xi + t, -w, w, P["roller_z"], ZP)
    outer = box(xo - t, xo + t, -w, w, P["roller_z"], ZP)
    return inner + outer


def axle_roller():
    return ycyl(1.5, -6.0, 6.0, XP, P["roller_z"], 16)


def pinion(a):
    x, y = motor_xy(a)
    m = cyl(PIN_OD / 2, Z_RGEAR[0], Z_RGEAR[1], (x, y), 48)
    return m - cyl(1.5, Z_RGEAR[0] - 1, Z_RGEAR[1] + 1, (x, y), 16)


def motor_n20(box_center_xy_fn, L, axis):
    pass


def n20_body(kind, **kw):
    """Pololu N20 outline + shaft.  kind 'y+' (body toward +y, shaft -y), 'y-' (body toward -y, shaft +y), 'z+' (spin: body toward -z from the top face, shaft +z)."""
    n = P["n20"]
    if kind == "sel":
        x, y0 = XW, Y_SEL
        m = box(x - n["w"] / 2, x + n["w"] / 2, y0, y0 + n["L_enc"], ZW - n["h"] / 2, ZW + n["h"] / 2) + ycyl(n["shaft_r"], y0 - n["shaft_L"], y0 + 0.01, x, ZW, 16)
    elif kind == "feed":
        x = XP
        m = box(x - n["w"] / 2, x + n["w"] / 2, Y_FEED - n["L"], Y_FEED, ZP - n["h"] / 2, ZP + n["h"] / 2) + ycyl(n["shaft_r"], Y_FEED - 0.01, Y_FEED + n["shaft_L"], x, ZP, 16)
    else:
        a = kw["a"]; x, y = motor_xy(a)
        body = box(-n["h"] / 2, n["h"] / 2, -n["w"] / 2, n["w"] / 2, Z_MOTOR_BOT, Z_MOTOR_TOP).rotate([0, 0, a]).translate([x, y, 0])
        m = body + cyl(n["shaft_r"], Z_MOTOR_TOP - 0.01, PIN_STUB_TOP, (x, y), 16)
    return m


def bearing_683(x, y, z, axis):
    if axis == "y":
        return ycyl(3.5, y[0], y[1], x, z, 32) - ycyl(1.5, y[0] - 1, y[1] + 1, x, z, 16)
    return cyl(3.5, z[0], z[1], (x, y), 32) - cyl(1.5, z[0] - 1, z[1] + 1, (x, y), 16)


def rods():
    """+y: steel, full length (pedestal to the cage plate).  -y: carbon, anti-rotation only, ends under the feed motor sleeve."""
    return [cyl(P["rod_r"], 7.5, Z_FRONT + 3.5, (P["rod_x"], P["rod_y"]), 16), cyl(P["rod_r"], 7.5, Z_SP0 + 11.5, (P["rod_x"], -P["rod_y"]), 16)]


def posts():
    return [cyl(P["post_r"], 1.0, BH[1], post_xy(a), 24) for a in P["post_ang"]]


def pin_cylinder():
    return cyl(1.5, 1.0, 40.0, (CX, 0), 24)


# ------------------------------------------------------------------ barrel
def spindle():
    zs = Z_SP0; bi, bo, bw = P["brg"]; zf = Z_FRONT
    zr0, zr1 = Z_RGEAR
    root = RING_PD / 2 - 1.25 * P["g_m"]
    m = cyl(P["sp_journal"], zs, zs + bw + 1.0, n=96) + cyl(P["spacer_r"], zs + bw, zr0 + 1.0)
    m += ring(root - 2.0, RING_OD / 2, zr0, zr1, (0, 0), 120) + cyl(root - 1.9, zr0, zr1, n=96)       # ring gear on a continuous hub (one solid)
    m += cyl(P["spacer_r"], zr1 - 1.0, zf) + cyl(P["sp_journal"], zf - 0.01, zf + bw, n=96)
    z_lip = zs + P["cart_L"] + 0.3
    bore = cyl(P["sp_bore"], zs - 1, z_lip, n=64) + cyl(P["lip_r"], z_lip - 1, zf + bw + 1, n=64)
    for s in (1, -1):
        lo = s * (P["sp_bore"] - P["rib_h"])
        bore -= box(-P["rib_w"] / 2, P["rib_w"] / 2, min(lo, s * (P["sp_bore"] + 0.5)), max(lo, s * (P["sp_bore"] + 0.5)), zs + 1.5, z_lip + 1)
    bore += mf.Manifold.cylinder(3.0, P["sp_bore"] + 1.5, P["sp_bore"], 64).translate([0, 0, zs - 0.01])      # lead-in cone 3 mm deep, mouth r 9.2 (journal r 10)
    return m - bore


def bearings_barrel():
    bi, bo, bw = P["brg"]
    return [ring(bi, bo, Z_SP0, Z_SP0 + bw, n=96), ring(bi, bo, Z_FRONT, Z_FRONT + bw, n=96)]


def electronics():
    """Controller on the plate pads (est. outlines): XIAO RP2040 21 x 17.5 x 4; drivers 12.7 x 15.2 x 3 (dual H-bridge carriers): two stacked over the
    XIAO's free area, one beside it.  Everything stays below z 14 (stored flanges)."""
    t = P["plate_t"] + 0.6
    d = {"hw_xiao": box(-13.0, 8.0, -35.0, -17.5, t, t + 4.0),
         "hw_driver_0": box(-13.0, -0.3, -33.5, -18.3, t + 4.4, t + 7.4),
         "hw_driver_1": box(-0.2, 12.5, -33.5, -18.3, t + 4.4, t + 7.4),
         "hw_driver_2": box(13.0, 25.7, -33.5, -18.3, t, t + 3.0)}
    return d


# ------------------------------------------------------------------ assembly
MATERIAL = dict(cf_resin=1.20, steel=7.85, carbon=1.55, bought=None)


def fixed_parts():
    d = {
        "rear_plate": (rear_plate(), "cf_resin", "print"),
        "rail": (rail(), "cf_resin", "print"),
        "bulkhead": (bulkhead(), "cf_resin", "print"),
        "housing": (housing(), "cf_resin", "print"),
        "housing_top": (housing_top(), "cf_resin", "print"),
        "cap": (cap(), "cf_resin", "print"),
        "worm": (worm(), "cf_resin", "print"),
        "pulley": (pulley(), "cf_resin", "print"),
        "roller": (roller(), "cf_resin", "print"),
        "hw_motor_sel": (n20_body("sel"), None, "bought"),
        "hw_motor_feed": (n20_body("feed"), None, "bought"),
        "hw_belt": (belt(), None, "bought"),
        "hw_axle_roller": (axle_roller(), "steel", "bought"),
        "hw_pin_cyl": (pin_cylinder(), "steel", "bought"),
        "hw_brg_barrel_rear": (bearings_barrel()[0], None, "bought"),
        "hw_brg_barrel_front": (bearings_barrel()[1], None, "bought"),
        "hw_brg_worm": (bearing_683(XW, (-8.0, -5.0), ZW, "y"), None, "bought"),
        "hw_brg_pulley": (bearing_683(XP, (3.2, 6.2), ZP, "y"), None, "bought"),
    }
    for i, a in enumerate(MOTOR_ANG):
        x, y = motor_xy(a)
        d["hw_motor_spin_%d" % i] = (n20_body("spin", a=a), None, "bought")
        d["pinion_%d" % i] = (pinion(a), "cf_resin", "print")
        d["hw_brg_pinion_%d" % i] = (bearing_683(x, y, (PIN_STUB_TOP - 2.4, PIN_STUB_TOP + 0.6), "z"), None, "bought")
    for nme, m in electronics().items():
        d[nme] = (m, None, "bought")
    for i, r in enumerate(rods()):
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
        _CACHE["carts"] = [cartridge(k) for k in range(P["n"])]
        _CACHE["tools"] = [tool(k) for k in range(P["n"])]
    return _CACHE


def assembly(phi=0.0, sel=0, s=0.0, spin=0.0):
    """Same API as rev 1.  phi: cylinder turn (deg) from the position with chamber `sel` at station 0; s: feed position; spin: barrel angle."""
    B = base(); out = {}
    for n, (m, mat, kind) in B["fixed"].items():
        out[n] = (m, "fixed")
    cyl_turn = phi - ANG * sel
    out["cylinder"] = (B["cyl"].translate([-CX, 0, 0]).rotate([0, 0, cyl_turn]).translate([CX, 0, 0]), "cylinder")
    out["carriage"] = (B["car"].translate([0, 0, finger_z(s)]), "carriage")
    out["spindle"] = (B["sp"].rotate([0, 0, spin]), "barrel")
    for k in range(P["n"]):
        c = B["carts"][k] + B["tools"][k]
        theta = ANG * k + cyl_turn
        if k == sel and abs(phi % 360.0) < 1e-6 and s > 0:
            zr = P["z_cyl0"] + s
            rot = spin if s >= STROKE - 1e-6 else 0.0
            m = c.rotate([0, 0, rot]).translate([0, 0, zr])
        else:
            m = place_cart(c, theta % 360.0, P["z_cyl0"])
        out["cart%d" % k] = (m, "cart%d" % k)
    return out


BOUGHT_MASS = {"hw_motor_sel": 10.5, "hw_motor_feed": 9.5, "hw_motor_spin_0": 9.5, "hw_motor_spin_1": 9.5, "hw_motor_spin_2": 9.5, "hw_motor_spin_3": 9.5,
               "hw_belt": 1.3, "hw_brg_barrel_rear": 5.0, "hw_brg_barrel_front": 5.0, "hw_brg_worm": 0.5, "hw_brg_pulley": 0.5,
               "hw_brg_pinion_0": 0.5, "hw_brg_pinion_1": 0.5, "hw_brg_pinion_2": 0.5, "hw_brg_pinion_3": 0.5,
               "hw_xiao": 3.0, "hw_driver_0": 1.6, "hw_driver_1": 1.6, "hw_driver_2": 1.6}


def part_table():
    B = base(); rows = []
    for n, (m, mat, kind) in B["fixed"].items():
        v = m.volume() / 1000.0
        mass = BOUGHT_MASS.get(n, v * MATERIAL[mat] if mat else 0.0)
        rows.append(dict(part=n, kind=kind, material=mat or "bought", volume_cm3=round(v, 2), mass_g=round(mass, 2)))
    for n, m in (("cylinder", B["cyl"]), ("carriage", B["car"]), ("spindle", B["sp"])):
        v = m.volume() / 1000.0
        rows.append(dict(part=n, kind="print", material="cf_resin", volume_cm3=round(v, 2), mass_g=round(v * 1.20, 2)))
    for k in range(P["n"]):
        v = B["carts"][k].volume() / 1000.0
        rows.append(dict(part="cartridge%d" % k, kind="print", material="cf_resin", volume_cm3=round(v, 2), mass_g=round(v * 1.20, 2)))
        rows.append(dict(part="tool%d: %s" % (k, TOOLS[k][0]), kind="bought", material="bought", volume_cm3=0.0, mass_g=TOOLS[k][1]))
    rows.append(dict(part="magnets (spare-bit cartridge 6x3, cylinder home, barrel 0/180, carriage park) (est.)", kind="bought", material="bought", volume_cm3=0.0, mass_g=1.2))
    rows.append(dict(part="hall switches x4 + wiring + zip ties (est.)", kind="bought", material="bought", volume_cm3=0.0, mass_g=5.0))
    rows.append(dict(part="screws and inserts: 4 x M3x8 DIN 7991, M2 / M1.6 (est.)", kind="bought", material="bought", volume_cm3=0.0, mass_g=5.0))
    return rows


def export(d=os.path.join(HERE, "toolhand_r2_stl")):
    import trimesh
    os.makedirs(d, exist_ok=True)
    B = base(); files = []
    items = [(n, m) for n, (m, mat, kind) in B["fixed"].items() if kind == "print"]
    items += [("cylinder", B["cyl"]), ("carriage", B["car"].translate([0, 0, finger_z(0)])), ("spindle", B["sp"]), ("cartridge_x5", B["carts"][0])]
    for n, m in items:
        me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :3]; F = np.asarray(me.tri_verts)
        f = os.path.join(d, n + ".stl"); trimesh.Trimesh(V, F, process=False).export(f); files.append(os.path.basename(f))
    return files


if __name__ == "__main__":
    rows = part_table()
    tot = sum(r["mass_g"] for r in rows)
    out = dict(params=P, E=E, stroke=STROKE, z=dict(z_cyl0=P["z_cyl0"], Z_CYL1=Z_CYL1, bulkhead=BH, z_sp0=Z_SP0, z_front=Z_FRONT), parts=rows, total_mass_g=round(tot, 1), stl=export())
    json.dump(out, open(os.path.join(HERE, "toolhand_r2_parts.json"), "w"), indent=1)
    for r in rows:
        print("%-60s %-8s %7.2f g" % (r["part"], r["kind"], r["mass_g"]))
    print("total %.1f g" % tot)
