"""Finger group of the Pointer Half-Gauntlet: hinge arm, splint with seat, wrap cup, tendon chain, gate, servo, FSR."""
from exo_core import *
import exo_core as C

ZS = 15.5                       # spine top (module seat face)
SEAT_FLOOR = 12.5
SPINE_HW = 10.8
GAP = 0.5                       # skin to splint inner wall
WALL = 1.6
WALL_Z_MIN = -1.5               # splint side walls end here (palm side open)
XB0 = 29.5                      # tendon block B rear face (stowed); R3a had 24, moved back 5.5 for the 5 mm slider travel
S0 = 45.0                       # shuttle rear face, stowed
THETA_EXT = 11.8                # finger flexion up to which the bit stays fully out (deg)
STROKE = 27.2
MM_PER_DEG = 0.454


def coupled_s(flex):
    """bit extension s (mm) for MCP flexion (deg): out while the finger points, tendon retracts it as the finger curls"""
    return float(np.clip(STROKE - MM_PER_DEG * (flex - THETA_EXT), 0.0, STROKE))


def dovetail_slot(x0, x1):
    pts = np.array([(-7.65, SEAT_FLOOR), (7.65, SEAT_FLOOR), (6.15, ZS), (-6.15, ZS)])
    pr = M.extrude(CS([pts]), x1 - x0)
    return pr.rotate((90, 0, 90)).translate((x0, 0, 0))


def hinge_arm():
    hub = cyl_y(12.8, 16.6, 0, 0, 4.8)
    link = box(0.0, 14.6, 12.8, 16.6, -5.0, 5.0)
    jog = box(14.6, 17.4, 12.8, 21.0, -5.0, 8.5)
    strap = box(17.4, 52.0, 17.2, 21.0, 0.5, 8.5)
    tower = box(17.4, 22.4, 17.2, 21.0, 8.5, 21.0)
    a = hub + link + jog + strap + tower
    a = a - cyl_y(12.7, 16.7, 0, 0, 1.6) - hex_y(12.7, 15.3, 5.7)                       # M3 bore, hex pocket that captures the nut (nut is fixed, the screw head is outside)
    for xs in (27.0, 41.0):                                                       # obround slots for the slider screws
        a = a - box(xs - 6.85, xs + 6.85, 17.0, 21.2, 2.65, 6.35) - cyl_y(17.0, 21.2, xs - 6.85, 4.5, 1.85) - cyl_y(17.0, 21.2, xs + 6.85, 4.5, 1.85)
    a = a - cyl_x(17.3, 22.5, 18.1, 19.4, 0.6)                                    # cord eyelet
    return a


def hinge_hardware():
    pin = cyl_y(12.2, 24.2, 0, 0, 1.5) + cyl_y(24.1, 26.8, 0, 0, 2.75)     # M3 x 12 socket head cap screw, head outside, hex key from the radial side
    out = dict(hinge_pin=pin)
    out["hinge_spacer"] = cyl_y(16.6, 18.0, 0, 0, 2.0) - cyl_y(16.6, 18.0, 0, 0, 1.55)
    out["bearing_a"] = cyl_y(18.0, 20.5, 0, 0, 3.0) - cyl_y(18.0, 20.5, 0, 0, 1.5)
    out["bearing_b"] = cyl_y(20.5, 23.0, 0, 0, 3.0) - cyl_y(20.5, 23.0, 0, 0, 1.5)
    out["hinge_shim"] = cyl_y(23.0, 24.1, 0, 0, 2.0) - cyl_y(23.0, 24.1, 0, 0, 1.55)
    out["bearing_retainer"] = cyl_y(23.0, 24.0, 0, 0, 4.4) - cyl_y(23.0, 24.0, 0, 0, 2.4)
    out["hinge_nut"] = hex_y(12.8, 15.2, 5.5) - cyl_y(12.7, 15.3, 0, 0, 1.5)
    out["slider_screws"] = union(*[cyl_y(12.6, 21.2, xs, 4.5, 1.25) + cyl_y(21.2, 22.4, xs, 4.5, 2.25) for xs in (27.0, 41.0)])
    out["slider_spacers"] = union(*[cyl_y(17.0, 21.2, xs, 4.5, 1.7) - cyl_y(17.0, 21.2, xs, 4.5, 1.3) for xs in (27.0, 41.0)])
    return out


def hex_y(y0, y1, af):
    r = af / np.sqrt(3.0)
    return M.cylinder(y1 - y0, r, r, 6).rotate((-90, 0, 0)).translate((0, y0, 0))


# --------------------------------------------------------------------------------------------- splint, seat, cup
def splint():
    x_in = 9.0
    outer = finger_loft(x_in, FT + 2.0, GAP + WALL, tip_clamp=FT - 7.5)
    cav = finger_loft(x_in - 1.0, FT + 2.0, GAP, tip_clamp=FT - 7.5)
    spine = box(x_in, FT + 9.0, -SPINE_HW, SPINE_HW, 5.0, ZS) + box(-7.9, x_in + 0.5, -10.6, 10.6, SEAT_FLOOR, ZS)
    s = outer + spine
    # rigid features that hang off the radial side
    s = s + box(17.8, 52.0, 9.5, 17.0, 0.5, 8.5)                       # slider ledge
    s = s + box(24.0, 86.0, 9.5, 22.6, 13.0, ZS) + box(76.0, 92.0, 9.5, 26.4, 13.0, ZS)      # tendon shelf
    s = s + box(24.0, 90.0, 13.5, 14.7, ZS, ZS + 1.5) + box(24.0, 80.0, 21.4, 22.6, ZS, ZS + 1.5)     # guide walls W1, W2
    s = s + box(XB0 - 2.0, XB0, 12.1, 22.6, ZS, 23.0)                  # B rear stop
    s = s + box(24.0, 25.5, 8.4, 13.4, ZS, 29.5)                       # return spring seat
    # pawl bracket: clevis (cheeks + top) on a column from the shelf
    s = s + box(76.0, 92.0, 6.4, 26.4, 33.2, 34.7) + box(76.0, 92.0, 6.4, 8.4, 29.5, 34.7) + box(76.0, 92.0, 13.4, 15.4, 29.5, 34.7)
    s = s + box(76.0, 92.0, 24.4, 26.4, ZS, 34.7)
    # rear stop wall and pogo block (module datum is x -0.9)
    s = s + box(-7.9, -1.3, -10.6, 10.6, ZS, 21.0)
    # cup frame: end wall, gate lug, servo block
    xe0, xe1 = FT + 2.0, FT + 6.0
    hw, zd, zp = fp(FT - 7.5)
    ow, ot, ob = hw + GAP + WALL, zd + GAP + WALL, zp + GAP + WALL
    s = s + box(xe0, xe1, -ow, ow, -ob, ot)
    s = s + box(FT + 2.0, FT + 9.0, -16.0, 12.6, 5.0, ZS)             # gate lug
    s = s + box(FT - 31.0, FT - 17.0, 9.2, 11.4, -9.0, 4.0)             # radial servo block
    s = s + box(FT - 17.0, FT - 3.0, 8.2, 10.8, -ob, -6.0)              # radial lower rail under the petal
    # --- cut the cavity, palm opening and windows
    s = s - cav
    s = s - box(x_in - 2, FT - 23.0, -20, 20, -30, WALL_Z_MIN)           # palm side open along the splint
    s = s - box(FT - 23.0, FT + 2.0, -1.0, 20, -30, WALL_Z_MIN)          # and on the radial half of the cup
    s = s - box(FT - 17.0, FT - 3.0, 0.0, 20, -ob - 1, 4.5)             # petal window, radial
    # dovetail slot, pogo holes, detent grooves, insert holes, post holes
    s = s - dovetail_slot(-1.3, FT + 9.5)
    for y in (-6.35, -3.81, -1.27, 1.27, 3.81, 6.35):
        s = s - cyl_x(-5.4, -1.2, y, 18.6, 0.76)
    s = s - box(-7.9, -5.4, -8.2, 8.2, 16.4, 20.8)                      # rear pocket for the pogo carrier, closed by the cap
    for xg in (13.0, 4.5):
        s = s - box(xg - 0.5, xg + 0.5, -9.4 - 1.5, -9.4 + 1.5, ZS - 0.35, ZS + 0.1)
    for xs in (27.0, 41.0):
        s = s - cyl_y(12.6, 17.1, xs, 4.5, 1.85)                         # M2.5 heat-set insert holes
    s = s - cyl_z(ZS - 5.0, ZS + 0.1, 75.0, 10.9, 1.05) - cyl_z(ZS - 5.0, ZS + 0.1, 82.0, 23.1, 1.05)
    s = s - cyl_x(XB0 - 2.1, XB0 + 0.1, 18.1, 19.4, 0.7)                # cord hole through the B rear stop
    s = s - cyl_x(23.9, 25.6, 10.9, 27.0, 1.0)                          # return spring rod seat
    s = s - cyl_y(6.3, 15.5, 90.0, 32.0, 1.0)                           # pawl pivot
    # gate key and button bores
    s = s - box(FT + 2.45, FT + 4.55, -16.1, -0.7, 8.6, 16.05) - cyl_z(8.5, 17.6, FT + 3.5, -11.0, 2.1)   # drop-latch pocket, 3.2 mm of travel
    # pocket for the TPU ulnar wall, window for the floating FSR floor
    hwt, zdt, zpt = fp(FT - 7.5)
    hwm = max(fp(x)[0] for x in np.linspace(FT - 17.0, FT - 3.0, 8))
    s = s - box(FT - 17.05, FT - 2.95, -hwm - 2.35, -hwm - 0.1, -zpt + 0.9, zdt - 0.9)
    s = s - box(FT - 15.4, FT - 3.6, -6.9, 6.9, -zpt - 3.0, -zpt + 0.4)
    return s


def gate_hardware():
    out = {}
    btn = cyl_z(12.0, 17.2, FT + 3.5, -11.0, 2.0)
    out["gate_key"] = box(FT + 2.5, FT + 4.5, -15.2, -0.8, 12.0, 15.8) - btn
    out["gate_button"] = btn
    return out


def cup_parts():
    """TPU ulnar wall, radial petal, tip cap, friction sleeve, servo and linkage, FSR floor"""
    out = {}
    xa, xb = FT - 17.0, FT - 3.0
    hwt, zdt, zpt = fp(FT - 7.5)
    hwm = max(fp(x)[0] for x in np.linspace(xa, xb, 8))
    out["ulnar_wall"] = box(xa, xb, -hwm - 0.2 - 2.0, -hwm - 0.2, -zpt + 1.0, zdt - 1.0)
    out["petal"] = box(xa, xb, 9.0, 10.8, -6.0, 4.0)
    # servo 16.5 x 8.2 x 16 on the radial side
    out["servo"] = box(52.5, 69.0, 13.6, 21.8, -12.0, 4.0)
    out["servo_bracket"] = box(52.5, 69.0, 11.4, 13.6, -12.0, 4.0)
    out["servo_horn"] = box(FT - 11.0, FT - 9.0, 17.0, 18.4, -8.5, -0.5)
    out["servo_rod"] = box(FT - 11.0, FT - 10.0, 10.8, 17.7, -0.8, 0.8)
    out["fsr_floor"] = box(FT - 15.0, FT - 4.0, -6.5, 6.5, -zpt - 1.8, -zpt - 0.6)
    out["fsr_puck"] = cyl_z(-zpt - 0.6, -zpt - 0.3, FT - 9.5, 0.0, 2.0)
    out["fsr"] = box(FT - 12.5, FT - 6.5, -3.0, 3.0, -zpt - 2.1, -zpt - 1.8)
    return out


def tip_cap():
    """TPU cap, zero gap to the skin, from the dome equator to the end wall (fills the cavity ring around the dome)"""
    hw, zd, zp = fp(FT - 7.5)
    cav = finger_loft(FT - 7.5, FT + 2.0, GAP, tip_clamp=FT - 7.5)
    dome = HM.to_manifold(HM.loft([HM.ring(np.array([x, 0, 0.0]), np.array([0, 1.0, 0]), np.array([0, 0, 1.0]), fp(min(x, FT))[0], fp(min(x, FT))[1], fp(min(x, FT))[2])
                                    for x in np.append(np.arange(FT - 8.0, FT, 0.5), FT)]))
    return cav - dome - box(FT - 9.0, FT + 3.0, -1.0, 12.0, -zp - 3.0, -1.5) - cup_parts()["ulnar_wall"]


# --------------------------------------------------------------------------------------------- tendon, shuttle, pawl
def tendon_moving(s):
    """parts that move with the bit stroke s: B (s/2), its sheave, S, LS, return spring, bit-side stack"""
    out = {}
    d2 = s / 2.0
    xb = XB0 + d2
    B = box(xb, xb + 30.0, 15.1, 21.1, 15.8, 23.0)
    B = B + box(xb + 30.0, xb + 40.0, 15.1, 21.1, 15.8, 17.4) + box(xb + 30.0, xb + 40.0, 15.1, 21.1, 21.4, 23.0)
    B = B - cyl_x(xb - 0.1, xb + 26.0, 18.1, 19.4, 1.8) - cyl_z(15.7, 23.1, xb + 36.0, 18.1, 1.6)
    out["tendon_B"] = B
    ax = xb + 36.0
    out["sheave_axle"] = cyl_z(15.8, 23.0, ax, 18.1, 1.5)
    out["sheave"] = cyl_z(17.4, 21.4, ax, 18.1, 3.2) - cyl_z(17.4, 21.4, ax, 18.1, 1.5)
    out["cartridge_spring"] = cyl_x(xb + 4.0, xb + 24.0, 18.1, 19.4, 1.5) - cyl_x(xb + 4.0, xb + 24.0, 18.1, 19.4, 0.8)
    out["cartridge_piston"] = cyl_x(xb + 1.0, xb + 4.0, 18.1, 19.4, 1.6)
    # shuttle S
    xs = S0 + s
    S = box(xs, xs + 39.0, 8.4, 13.4, ZS, 29.5)
    S = S - cyl_x(xs - 0.1, xs + 33.0, 10.9, 27.0, 1.2)                                    # rod bore
    S = S - box(xs + 1.8, xs + 31.0, 9.7, 12.1, ZS - 0.1, 17.9)                            # stop slot underneath
    S = S - cyl_y(8.3, 11.4, xs + 26.2, 22.5, 1.6) - box(xs + 26.2, xs + 39.1, 8.3, 11.4, 21.0, 24.0)   # peg pocket opening forward
    S = S - box(xs + 5.0, xs + 7.4, 9.4, 12.4, 27.1, 29.6) - box(xs + 31.4, xs + 33.8, 9.4, 12.4, 27.1, 29.6)   # pawl notches
    S = S + box(xs + 18.0, xs + 24.0, 13.4, 14.8, 19.0, 21.0)                              # LS lug
    out["tendon_S"] = S
    out["return_rod"] = cyl_x(25.5, xs + 30.0, 10.9, 27.0, 1.0)
    out["return_spring"] = cyl_x(25.5, xs, 10.9, 27.0, 1.35) - cyl_x(25.5, xs, 10.9, 27.0, 1.05)
    out["LS"] = box(xs + 18.0, xs + 24.0, 13.4, 14.8, 19.0, 21.0) if False else None
    return out


def fixed_hardware():
    out = {}
    out["stop_post"] = cyl_z(ZS - 4.0, 17.5, 75.0, 10.9, 1.0)
    out["anchor_post_A"] = cyl_z(ZS - 4.0, 21.0, 82.0, 23.1, 1.0)
    # pawl: lever on a Ø2 pivot with a steel dowel tooth
    out["pawl_pivot"] = cyl_y(6.5, 15.3, 90.0, 32.0, 0.95)
    out["pawl"] = (box(78.0, 92.0, 9.0, 12.0, 31.0, 33.0) - cyl_y(8.9, 12.1, 90.0, 32.0, 1.0)) + cyl_y(9.5, 11.9, 78.4, 30.5, 1.0)
    return out


def cords(flex, s):
    """Dyneema cord: drum anchor -> wrap -> tangent -> eyelet E -> B -> sheave -> A  /  sheave -> S lug, drawn in the finger frame"""
    R = 13.0
    th = np.radians(flex)
    E = np.array([20.0, 18.1, 19.4])
    xe, ze = E[0], E[2]
    # drum is fixed in the hand frame; express in finger frame by rotating by -flex
    def to_f(px, pz):
        c, sn = np.cos(-th), np.sin(-th)
        # point (px, pz) in the hand frame -> finger frame
        return np.array([px * np.cos(th) - (-pz) * 0 + 0, 0, 0])
    a_anchor = np.radians(135.0)
    pe = np.array([xe, ze])
    d = np.linalg.norm(pe)
    # tangent point (hand frame) for E rotated into the hand frame
    ex_h = xe * np.cos(th) + ze * np.sin(th)
    ez_h = -xe * np.sin(th) + ze * np.cos(th)
    d = np.hypot(ex_h, ez_h)
    phi_e = np.arctan2(ez_h, ex_h)
    phi_t = phi_e + np.arccos(R / d)
    ang = np.linspace(a_anchor, phi_t, 14)
    pts_h = [(R * np.cos(a), R * np.sin(a)) for a in ang] + [(ex_h, ez_h)]
    # back to the finger frame
    pts = []
    for (px, pz) in pts_h:
        fx = px * np.cos(th) - pz * np.sin(th)
        fz = px * np.sin(th) + pz * np.cos(th)
        pts.append((fx, 18.8, fz))
    pts[-1] = tuple(E)
    xb = XB0 + s / 2.0
    c1 = list(pts) + [(XB0 - 1.0, 18.1, 19.4), (xb + 1.0, 18.1, 19.4)]
    ax = xb + 36.0
    c2 = [(82.0, 23.1, 19.4), (ax + 0.0, 23.1, 19.4), (ax + 3.2, 18.1, 19.4), (ax, 14.9, 19.4), (S0 + s + 18.0, 14.1, 19.4)]
    return dict(cord_C1=tube_path(c1, 0.19, 8), cord_C2=tube_path(c2, 0.19, 8))


def finger_group(s):
    out = {}
    out["hinge_arm"] = (hinge_arm(), "finger", "shell")
    for n, m in hinge_hardware().items():
        out[n] = (m, "finger", "steel")
    out["splint"] = (splint(), "finger", "shell")
    for n, m in gate_hardware().items():
        out[n] = (m, "finger", "steel")
    for n, m in cup_parts().items():
        out[n] = (m, "finger", "pad" if n in ("ulnar_wall", "petal") else ("motor" if n.startswith("servo") else "electronics"))
    out["tip_cap"] = (tip_cap(), "finger", "pad")
    for n, m in fixed_hardware().items():
        out[n] = (m, "finger", "steel")
    for n, m in tendon_moving(s).items():
        if m is not None:
            out[n] = (m, "finger", "shell" if n in ("tendon_B", "tendon_S") else "steel")
    return out


if __name__ == "__main__":
    for n, (m, g, k) in finger_group(0.0).items():
        print(n, round(vol(m)), [round(float(v), 1) for v in m.bounding_box()])
