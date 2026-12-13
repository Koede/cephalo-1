"""Cephalo-2 revolver tool hand, rev R2-lite ("all N20", central lead-screw feed): parametric CAD (2026-12-11).
R2-lite = the R2 "all N20" build with the two choices Forest made on 2026-12-11: three spin motors (option B) and the feed as a linear extender in the
centre of the cylinder (option L1).  The belt carriage, rods, roller and pulley of the first R2 are gone (git history 79c53ad has that build).

Shrinks rev 1 (toolhand_revolver_cad.py) as chosen on the shrink-study card:
  * short tools (cartridge holds the bit directly): chamber 82 -> 61 mm, stroke 90 -> 69 mm
  * selector: Pololu N20 30:1 (encoder) + printed 1-start worm (PD 8) on a printed z15 m1 wheel under the cylinder (15:1, self-locking)
  * feed: Pololu N20 30:1 (encoder) standing on the rear plate, a printed spur train in the plate (z10 - z10 - z10 - z12) turns a 2 mm-lead printed screw on the
    cylinder axis inside a stationary slotted tube; the nut carries an arm that goes out through slits in the rotating sleeve, the wheel and the chamber's
    inner wall and pushes the cartridge flange from behind.  The cylinder turns on the tube.  The arm parks under the wheel for a turn.
  * spin: five Pololu N20 75:1 (every 72 deg: no net side force; chosen 2026-12-11 for drill speed and screw-driving torque) turning a printed z42 m0.8 ring gear on the barrel through z12 pinions (3.5:1)
  * controller: RP2040-Zero-class board + four Pololu DRV8874 single drivers + D24V5F5 buck + hall switches (boxes only)
Same frame as rev 1: z = tool axis, z = 0 = bottom face of the coupler's hand base, cylinder axis at x = -E.  mm, g.
Spin gears and the feed train carry real involute teeth (toolhand_r2_gears.py); the worm, wheel, screw and nut are tip-cylinder envelopes in the sweeps and real in the STLs (toolhand_r2_gearcheck.py meshes them).\nOutboard bearings are 683ZZ (3 x 7 x 3), barrel bearings 6704-2RS.
"""
import os, json, math
import numpy as np
import manifold3d as mf
from toolhand_revolver_cad import cyl, ring, box, ycyl, sector, hexprism, hull_circles, N
import toolhand_r2_lighten as LT
import toolhand_r2_gears as G
from shapely.geometry import Point as SPoint, Polygon as SPoly
from shapely.ops import unary_union as _union
LIGHTEN = not os.environ.get('R2_NOLIGHTEN')                    # isogrid lightening pockets on the heavy printed parts (R2_NOLIGHTEN=1 gives the solid build)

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
    cart_r=7.5, cart_L=24.0, groove_w=3.0, groove_d=1.5, neck_r=5.0, neck_L=4.0, flange_L=2.4,
    hex_af=6.45, hex_depth=16.0, mag_r=3.1, mag_h=3.0,
    n=5, pitch=17.0, ch_r=7.8, ch_wall=0.8, rib_w=2.4, rib_h=1.5, slot_w=7.0, ch_L=24.0 + 34.0 + 3.0,
    hub_r=4.5, pin_r=2.0, web_t=2.0,
    z_cyl0=22.7,                                                # wheel z 8.2..13.2 above the parked arm (4.8..7.8); stored flange bottoms at z0 - 6 = 16.7
    rail_r=(20.0, 22.5), rail_gap_y=3.5, rail_lo_r=(18.0, 22.5), rail_lo_gap=0.3, groove_w2=4.0, rib_w2=3.4, bulk_bore_r=8.4,
    # central feed ("linear extender"): stationary slotted tube, rotating sleeve, lead screw, nut + arm
    col_r=(3.7, 4.9), sleeve_r=(5.2, 6.4), slit_w=3.5, cyl_slit_w=3.9, arm_w=2.9, arm_t=3.5, arm_head_w=5.0, arm_head_r0=8.8, arm_r1=13.5, nut_L=7.2, nut_r=3.4, nut_up=2.4,
    screw_r=2.5, screw_lead=2.0, nut_clr=0.12, arm_park_top=7.8, arm_gap=0.2,
    pm_d=3.0, pm_h=1.5, pm_off=3.7, rear_bore=1.2,                    # pull-back magnets (3 x 1.5 N52): one in the arm head, one in each cartridge flange, opposite poles
    feed_az=84.0, gA_z=10, gI_z=10, gB_z=12, g1_m=1.0, g1_b=2.0, gear_z0=0.8, gear_z1=3.0 - 0.2,
    post_r=2.0, post_R=25.5, post_ang=(40.0, 340.0, 190.0),
    sp_bore=7.8, sp_journal=9.95, lip_r=6.3, brg=(10.0, 13.5, 4.0), seat_bo=13.62, seat683=3.62, spacer_r=11.5,
    plate_t=3.0,
    # worm / wheel
    worm_pd=8.0, wheel_z=15, wheel_m=1.0, wheel_zc=10.7, wheel_t=5.0,
    # spin ring gear
    ring_z=40, pin_z=12, g_m=0.8, g_b=6.0, backlash_dR=0.15,                # 40 = 5 x 8: all five pinions (72 deg apart) see the same tooth phase
    pin_x=0.3, ring_x=-0.3, g_ha=0.8, g_thin=0.05, feed_x=0.2, feed_ha=0.9, wheel_x=0.12, wheel_ha=0.8, wheel_thin=0.15, worm_thin=0.1, worm_bl=0.1,   # real tooth data (profile shifts sum to 0 on the spin pair)
    bore_r=1.6, dflat=1.0, dbore_r=1.55, dbore_flat=1.05,                # printed bores on the D shafts (flat 2.5 across) and on d3 pins
    # N20 outline (Pololu 12 V HPCB): body 12 x 10, length 25.6 (no encoder) / 32.5 (encoder), 3 mm D shaft 9 mm long, gearbox 9 mm
    n20=dict(w=12.0, h=10.0, L=25.6, L_spin=25.6, L_enc=32.9, shaft_r=1.5, shaft_L=9.0),
)
if os.environ.get("R2_OVERRIDE"):                                # study variants only (toolhand_r2_min_study.py); the default build is unchanged
    P.update(json.loads(os.environ["R2_OVERRIDE"]))
ANG = 360.0 / P["n"]                                            # chamber spacing (72 deg for 5)
E = P["pitch"] / (2 * math.sin(math.pi / P["n"]))
CX = -E
Z_CYL1 = P["z_cyl0"] + P["ch_L"]                               # 83.7
BH = (Z_CYL1 + 0.5, Z_CYL1 + 3.0)                              # bulkhead 84.2 .. 86.7
Z_SP0 = Z_CYL1 + 8.0                                           # barrel rear face 91.7
STROKE = Z_SP0 - P["z_cyl0"]                                   # 69.0
RING_PD = P["ring_z"] * P["g_m"]; RING_OD = RING_PD + 2 * P["g_m"]
PIN_PD = P["pin_z"] * P["g_m"]; PIN_OD = PIN_PD + 2 * P["g_m"]
MOTOR_R = (RING_PD + PIN_PD) / 2 + P["backlash_dR"]            # pinion centre radius: nominal 20.8 + 0.15 so a printed mesh has backlash (verified against rack-cut z12/z40)
MOTOR_ANG = tuple(P.get("motor_ang", (0.0, 72.0, 144.0, 216.0, 288.0)))   # five motors, 72 deg apart: no net gear side force on the barrel bearings
XW = CX - (P["wheel_z"] * P["wheel_m"] + P["worm_pd"]) / 2 - P["wheel_x"] * P["wheel_m"] - P["worm_bl"]    # worm axis x (11.5 from the cylinder axis, on the -x side: the +x side is the arm's path)
ZW = P["wheel_zc"]                                             # worm and wheel mid-plane height
Y_SEL = 7.4                                                    # selector motor face (|y|); the selector subassembly is built toward +y and mirrored to -y
# feed gear train in the rear plate: A (on the screw) - idler 1 - idler 2 - B (on the feed motor shaft), centres collinear at azimuth feed_az from the cylinder axis
GA_R, GI_R, GB_R = P["gA_z"] * P["g1_m"] / 2, P["gI_z"] * P["g1_m"] / 2, P["gB_z"] * P["g1_m"] / 2
_BL = 0.1                                                                   # backlash allowance per feed mesh (mm of centre distance)
_c_ai = G.mesh_cd(P["gA_z"], P["feed_x"], P["gI_z"], P["feed_x"], P["g1_m"]) + _BL
_c_ib = G.mesh_cd(P["gI_z"], P["feed_x"], P["gB_z"], P["feed_x"], P["g1_m"]) + _BL
_D = [0.0, _c_ai, 2 * _c_ai, 2 * _c_ai + _c_ib]                            # cumulative centre distances from the column axis (real involute meshes, profile shift 0.2)
_fa = math.radians(P["feed_az"]); _u = (math.cos(_fa), math.sin(_fa)); _v = (-math.sin(_fa), math.cos(_fa))
def _gc(d, off=0.0):
    return (CX + d * _u[0] + off * _v[0], d * _u[1] + off * _v[1])
GA, GI1, GI2, GB = _gc(_D[0]), _gc(_D[1]), _gc(_D[2]), _gc(_D[3])
FEED_D = _D[3]                                                 # 31 mm: the motor stands outside the chamber envelope (r 23.06)
FEED_MOTOR_FACE = 10.0                                         # motor gearbox face z (shaft 9 long reaches z 1.0, 0.2 above the pocket floor, inside the gear bore)
ARM_TOP0 = P["z_cyl0"] - P["neck_L"] - P["flange_L"] - P["arm_gap"]   # arm top (push face) when it touches the stored flange (s = 0)
Z_FRONT = Z_SP0 + 28.0                                         # front barrel bearing / cage plate bottom
Z_RGEAR = (Z_SP0 + 21.6, Z_SP0 + 27.6)                         # ring gear and pinion z range
Z_TUBE_TOP = Z_SP0 + 21.0
Z_MOTOR_BOT = Z_SP0 - 4.2                                      # motor sits on four corner pads 0.8 above the bulkhead
Z_MOTOR_TOP = Z_MOTOR_BOT + P["n20"]["L_spin"]                # Z_SP0 + 21.4 (150:1 gearbox, 26 mm)
LUG_AZ = (100.0, 180.0, 220.0)
TIE_AZ = (36.0, 108.0, 252.0, 324.0)                           # four M2 x 35 tie screws clamp cap, housing_top and housing onto bosses on the bulkhead (az 180 stays free: the feed column)
TIE_R = RING_OD / 2 + 4.4
Z_BOSS = BH[1] + 7.0                                           # bulkhead boss top (insert bore r1.5 from z 89.2)
TIE_CAP_T = 2.7; TIE_CB_R = 2.1; TIE_CB_D = 2.3
PIN_STUB_TOP = Z_MOTOR_TOP + P["n20"]["shaft_L"]               # shaft tip (Z_SP0 + 30.4)


def dbore(r, z0, z1, c=(0.0, 0.0), ang=0.0, flat=None, n=64):
    """Round bore with the D flat of a Pololu 3 mm D shaft (flat 2.5 across): axis z, flat on the +x side of the frame rotated by ang about c."""
    flat = P["dbore_flat"] if flat is None else flat
    m = cyl(r, z0, z1, n=n) - box(flat, r + 1.0, -r - 1.0, r + 1.0, z0 - 1, z1 + 1)
    return m.rotate([0, 0, ang]).translate([c[0], c[1], 0])


def tie_xy(a):
    return TIE_R * math.cos(math.radians(a)), TIE_R * math.sin(math.radians(a))


def _tubes_near(a):
    return [t for t in MOTOR_ANG if abs(((t - a + 180) % 360) - 180) < 40]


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
    c -= box(-P["groove_w2"] / 2, P["groove_w2"] / 2, -(P["cart_r"] + 1), -(P["cart_r"] - P["groove_d"]), zg, P["cart_L"] + 1)    # -y groove wider than +y: the cartridge loads one way only
    c -= hexprism(P["hex_af"], P["cart_L"] - P["hex_depth"], P["cart_L"] + 1)
    c -= cyl(P["mag_r"], P["cart_L"] - P["hex_depth"] - P["mag_h"], P["cart_L"] - P["hex_depth"] + 0.01, n=32)
    c -= cyl(P["rear_bore"], -P["neck_L"] - P["flange_L"] - 1, 4.0, n=32)
    zr = -P["neck_L"] - P["flange_L"]                                                              # flange rear face (the arm's push face)
    c -= cyl(P["pm_d"] / 2 + 0.05, zr - 1, zr + P["pm_h"] + 0.1, (-P["pm_off"], 0.0), 24)         # pull-back magnet pocket (magnet 0.1 below the face)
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
def sleeve_slit(k, z0, z1, r0=3.5, r1=7.0, w=None):
    """Radial slit (width slit_w) at the angle of chamber k, from r0 to r1 about the cylinder axis (the arm's way out through the sleeve and the chamber's inner wall)."""
    w = P["cyl_slit_w"] if w is None else w
    return box(r0, r1, -w / 2, w / 2, z0, z1).rotate([0, 0, ANG * k]).translate([CX, 0, 0])


def cylinder(real=False):
    """Cylinder: rotating sleeve (r 4.8..6.0) on the stationary column, five chamber tubes fused to it, three web rings, worm wheel z15 m1 at the foot.
    Every chamber has a radial slit through the sleeve, the wheel and the chamber's inner wall for the feed arm.  No pin, no outer finger slot."""
    z0, z1 = P["z_cyl0"], Z_CYL1
    wz0, wz1 = ZW - P["wheel_t"] / 2, ZW + P["wheel_t"] / 2
    r_tip = (P["wheel_z"] + 2) * P["wheel_m"] / 2
    s0, s1 = P["sleeve_r"]
    zmid = (z0 + z1) / 2 - P["web_t"] / 2
    if LIGHTEN:                                                          # sleeve only where it bears on the column or carries a web ring: wheel up to the first web, a hub ring at the middle web, 6 mm at the top
        parts = [ring(s0, s1, wz0, z0 + P["web_t"], (CX, 0), 96), ring(s0, s1, zmid, zmid + P["web_t"], (CX, 0), 96), ring(s0, s1, z1 - 6.0, z1, (CX, 0), 96)]
    else:
        parts = [ring(s0, s1, wz0, z1, (CX, 0), 96)]                   # sleeve from the wheel to the top
    if real:                                                           # real z15 m1 wheel: a tooth centred on every slit (slits every 72 deg = 3 pitches)
        parts.append(G.gear_prism(G.gear_poly(P["wheel_z"], P["wheel_m"], x=P["wheel_x"], ha=P["wheel_ha"], tooth_at=0.0, thin=P["wheel_thin"], center=(CX, 0)), wz0, wz1) - cyl(s0, wz0 - 1, wz1 + 1, (CX, 0), 96))
    else:
        parts.append(ring(s0, r_tip, wz0, wz1, (CX, 0), 96))           # worm wheel z15 m1 b5 (tip circle envelope)
    for zw in (z0, zmid, z1 - P["web_t"]):
        for k in range(P["n"]):
            a = ANG * k + ANG / 2
            sp = box(s1 - 0.5, E * math.cos(math.radians(ANG / 2)) + 1.0, -1.6, 1.6, zw, zw + P["web_t"]).rotate([0, 0, a]).translate([CX, 0, 0])
            parts.append(sp)
    for k in range(P["n"]):
        parts.append(place_cart(cyl(P["ch_r"] + P["ch_wall"], z0, z1), ANG * k))
    m = mf.Manifold.batch_boolean(parts, mf.OpType.Add)
    cut = []
    for k in range(P["n"]):
        bore = cyl(P["ch_r"], z0 - 1, z1 + 1, n=64)
        for s_ in (1, -1):
            rw = P["rib_w"] if s_ > 0 else P["rib_w2"]
            lo = s_ * (P["ch_r"] - P["rib_h"]); bore -= box(-rw / 2, rw / 2, min(lo, s_ * (P["ch_r"] + 0.5)), max(lo, s_ * (P["ch_r"] + 0.5)), z0 - 2, z1 + 2)
        cut.append(place_cart(bore, ANG * k))
        cut.append(sleeve_slit(k, wz0 - 1, z1 + 1, 4.0, E - P["ch_r"] + 0.3))          # sleeve + wheel root + web + inner chamber wall
        cut.append(sleeve_slit(k, wz0 - 1, wz1 + 1, 4.0, r_tip + 0.5))                 # through the wheel teeth, wheel zone only
    return m - mf.Manifold.batch_boolean(cut, mf.OpType.Add)


# ------------------------------------------------------------------ fixed frame
HAND_SCREW_R, HAND_SCREW_AZ = 13.0, (50.0, 170.0, 240.0, 355.0)
FEED_SCREWS = [_gc((_D[0] + _D[1]) / 2, 7.4), _gc((_D[0] + _D[1]) / 2, -7.4), _gc((_D[2] + _D[3]) / 2, 7.4), _gc((_D[2] + _D[3]) / 2, -7.4)]   # M2 x 3 self-tapping into the plate; ears at both ends of the cover (the middle -y side would block the hand-screw seats)
DELTA = 133.0


def hand_screws():
    return [(HAND_SCREW_R * math.cos(math.radians(a - DELTA)), HAND_SCREW_R * math.sin(math.radians(a - DELTA))) for a in HAND_SCREW_AZ]


def worm_tower():
    """Holds the 683ZZ at the worm's free end (nose y -8..-3 ends in a bearing y -8..-5).  Built toward -y, mirrored by the caller."""
    t = P["plate_t"]
    m = box(XW - 3.8, XW + 3.8, -10.8, -5.5, t - 0.01, ZW + 5.0)
    m -= ycyl(P["seat683"], -8.8, -3.8, XW, ZW, 64)                                   # the bearing sits on the floor at y -8.8
    m -= ycyl(1.9, -11.8, -8.7, XW, ZW, 24)
    return m


def selector_cradle():
    """Side walls around the selector N20 (outer 12 x 10 + clearance 0.1), strap over it beyond the stored necks' sweep (y > 29)."""
    t = P["plate_t"]; w = P["n20"]["w"] / 2 + 0.1; h = P["n20"]["h"] / 2
    y0, y1 = 9.6, Y_SEL + P["n20"]["L_enc"]; yb = Y_SEL + 25.6                         # beyond yb the encoder PCB overhangs 0.25 mm each side: inner half-width 6.4
    w2 = P["n20"]["w"] / 2 + 0.4
    m = box(XW - w - 1.4, XW - w, y0, yb, t - 0.01, ZW + h) + box(XW + w, XW + w + 1.4, y0, yb, t - 0.01, ZW + h)
    m += box(XW - w2 - 1.4, XW - w2, yb - 0.01, y1, t - 0.01, ZW + h) + box(XW + w2, XW + w2 + 1.4, yb - 0.01, y1, t - 0.01, ZW + h) + box(XW - w2 - 1.4, XW - w, yb - 0.01, yb + 0.01, t - 0.01, ZW + h) + box(XW + w, XW + w2 + 1.4, yb - 0.01, yb + 0.01, t - 0.01, ZW + h)
    for sx in (-1, 1):                                                                   # wall posts and a strap over the motor (connector side UP: the encoder board hangs above the motor)
        x0, x1 = (XW - w - 1.4, XW - w) if sx < 0 else (XW + w, XW + w + 1.4)
        m += box(x0, x1, 29.0, 32.0, ZW + h - 0.01, ZW + h + 1.4)
    m += box(XW - w - 1.4, XW + w + 1.4, 29.0, 32.0, ZW + h + 0.05, ZW + h + 1.4)
    return m


def board_pads():
    t = P["plate_t"]
    return box(-13.5, 33.0, -35.5, -16.5, t - 0.01, t + 0.6)


def my(m):
    """The selector subassembly is modelled toward +y (rev 1) and mirrored here to -y so the feed train can use the +y side."""
    return m.mirror([0, 1, 0])


def rear_plate():
    t = P["plate_t"]
    cs = [(0, 0, 21.0), (26.0, 0, 9.0), (26.0, 8.5, 4.0), (26.0, -8.5, 4.0), (CX, 23.0, 6.0), (CX, -12.0, 8.0),
          (XW, -(Y_SEL + P["n20"]["L_enc"] - 4.0), 8.0), (-17.0, -23.0, 8.0), (0.0, -26.0, 9.5), (18.0, -26.0, 8.5), (31.0, -27.0, 8.0),
          (GB[0], GB[1], GB_R + 3.0)] + [(*post_xy(a), 4.2) for a in P["post_ang"]]
    m = hull_circles(cs, 0, t)
    for a in P["post_ang"]:
        m += cyl(4.0, t - 0.01, t + 10.0, post_xy(a), 32)                  # boss up to z 13: rail_low sits on it
    m += my(worm_tower() + selector_cradle()) + board_pads()
    m -= cyl(4.6, -1, t + 1, n=32)
    m += ring(9.3, 16.7, 0, t, n=96)
    m -= cyl(4.6, -1, t + 1, n=32)
    for a in P["post_ang"]:
        m -= cyl(P["post_r"] + 0.05, 1.0, t + 11, post_xy(a), 24)
    for x, y in hand_screws():
        m -= cyl(1.7, -1, t + 1, (x, y), 24) + mf.Manifold.cylinder(1.75, 1.6, 3.1, 24).translate([x, y, t - 1.75])
    m -= my(box(XW - 5.8, XW + 5.8, -5.6, 5.6, t - 0.8, t + 1.0))                  # relief under the worm crest
    # gear train pockets (open to the top, floor 0.8 thick), covered by the feed base
    gz0, gz1 = P["gear_z0"], t + 0.01
    for c, r in ((GA, GA_R + P["g1_m"] + 0.4), (GI1, GI_R + P["g1_m"] + 0.4), (GI2, GI_R + P["g1_m"] + 0.4), (GB, GB_R + P["g1_m"] + 0.4)):
        m -= cyl(r, gz0, gz1, c, 64)
    for c in (GI1, GI2):
        m -= cyl(1.62, 0.3, gz0 + 0.01, c, 48)                                    # idler pin sockets (d3 steel pins)
    # four M2 x 3 self-tapping screws hold the feed base: blind holes d1.7 in the plate (floor z 0.5)
    for sx, sy in FEED_SCREWS:
        m -= cyl(0.85, 0.5, t + 0.01, (sx, sy), 16)
    if LIGHTEN:
        m = m - plate_pockets(m)
    return m


def plate_pockets(m):
    """Isogrid pockets (rib 1.6, pitch 9) cut from the underside (z 0 .. 1.8, 1.2 mm skin on top) outside the hand base's contact disc (r 17.5), clear of the gear
    pockets (+2.5), post bosses (r 6), feed-base screws (3), the selector tower and cradle (+2), the worm relief and the plate edge (2.5 rim)."""
    fp = LT.footprint(m)
    keep = [SPoint(0, 0).buffer(17.5)]
    keep += [SPoint(*c).buffer(r + 1.4 + 2.5) for c, r in ((GA, GA_R), (GI1, GI_R), (GI2, GI_R), (GB, GB_R))]
    keep += [SPoint(*post_xy(a)).buffer(6.0) for a in P["post_ang"]] + [SPoint(*q).buffer(3.0) for q in FEED_SCREWS]
    keep += [LT.footprint(my(worm_tower() + selector_cradle())).buffer(2.0), LT.footprint(my(box(XW - 5.8, XW + 5.8, -5.6, 5.6, 0, 1))).buffer(2.0)]
    region = fp.buffer(-2.5).difference(_union(keep))
    pk = LT.cells(region, rib=1.6, pitch=9.0, min_area=20.0, corner=0.6)
    pm = LT.to_manifold(pk, -0.01, 1.8)
    return pm if pm is not None else mf.Manifold()


def rail():
    """Anti-ejection gate for the stored cartridges: a C-ring under the chambers' flanges' top face (flange top z0 - 4 .. rail bottom z0 - 3.5 (0.5 gap)).
    The station hole (cart_r + 0.4) lets the flange through; the outward slot keeps the ring from leaving a splinter beside it."""
    z0 = P["z_cyl0"] - P["neck_L"] + 0.5; z1 = z0 + 3.0
    m = ring(P["rail_r"][0], P["rail_r"][1], z0, z1, (CX, 0), 120)
    for a in P["post_ang"]:
        m += cyl(3.6, z0, z1, post_xy(a), 32) + cyl(3.0, z0 - 3.2, z0 + 0.01, post_xy(a), 32)         # stub down onto the rail_low pad (z 16.0): sets the rail height
        m -= cyl(P["post_r"] + 0.05, z0 - 4, z1 + 1, post_xy(a), 24)
    m -= box(0.0, 40.0, -P["rail_gap_y"], P["rail_gap_y"], z0 - 4, z1 + 1)
    m -= cyl(P["cart_r"] + 0.4, z0 - 1, z1 + 1, n=64)
    for s in (1, -1):
        m -= box(0.0, 40.0, -0.01 if s > 0 else -P["rail_gap_y"] - 1.0, P["rail_gap_y"] + 1.0 if s > 0 else 0.01, z0 - 1, z0 + 0.6)
    return m


def rail_low():
    """Home stop under the stored flanges: a ring (r 18..22.5, z flange rear - 0.3 - 3 .. flange rear - 0.3) on the same three posts, open to +x like the upper rail but with the arm's lane
    (|y| < 3.2) cut from the cylinder axis out.  The flange rests 0.3 mm above it, so a cartridge the arm magnet drags down stops there; at the station two lunes either side of the lane catch it."""
    zt = P["z_cyl0"] - P["neck_L"] - P["flange_L"] - P["rail_lo_gap"]; z0 = zt - 3.0
    m = ring(P["rail_lo_r"][0], P["rail_lo_r"][1], z0, zt, (CX, 0), 120)
    for a in P["post_ang"]:
        m += cyl(3.6, z0, zt, post_xy(a), 32)
        m -= cyl(P["post_r"] + 0.05, z0 - 1, zt + 1, post_xy(a), 24)
    m -= box(CX, 40.0, -3.2, 3.2, z0 - 1, zt + 1)
    for hx, hy in hand_screws():                                                                           # driver windows over the hand-base screws
        m -= cyl(3.5, z0 - 1, zt + 1, (hx, hy), 40)
    clear = LT.footprint(my(worm_tower() + selector_cradle()) + n20_body("sel")).buffer(1.0)               # the selector unit (tower, cradle, motor) reaches up to z 17
    m = m - LT.to_manifold(clear, z0 - 1, zt + 1)
    pads = mf.Manifold.batch_boolean([cyl(3.8, z0 - 0.5, zt + 0.5, post_xy(a), 32) for a in P["post_ang"]], mf.OpType.Add)
    keep = [q for q in m.decompose() if mf.Manifold.batch_boolean([q, pads], mf.OpType.Intersect).volume() > 0.5]
    return mf.Manifold.batch_boolean(keep, mf.OpType.Add)                                                  # a stub cut off from the posts would float: dropped


def bulkhead():
    z0, z1 = BH
    cs = [(CX, 0, E + P["ch_r"] + P["ch_wall"] + 0.5), (0, 0, 19.5)] + [(*post_xy(a), 4.0) for a in P["post_ang"]] + [(*motor_xy(a), 8.6) for a in MOTOR_ANG]
    m = hull_circles(cs, z0, z1)
    m -= cyl(P["bulk_bore_r"], z0 - 1, z1 + 1, n=64)
    m -= mf.Manifold.cylinder(1.0, P["bulk_bore_r"] + 1.0, P["bulk_bore_r"], 64).translate([0, 0, z0 - 0.01])     # 1 mm lead-in chamfer
    m -= cyl(P["col_r"][1] + 0.25, z0 - 1, z1 + 1, (CX, 0), 48)                       # the stationary column passes through
    m -= box(CX + 2.5, -7.0, -P["slit_w"] / 2 - 0.2, P["slit_w"] / 2 + 0.2, z0 - 1, z1 + 1)  # the arm's slot from the column bore to the station bore
    for a in P["post_ang"]:
        m -= cyl(P["post_r"] + 0.05, z0 - 1, z1 - 0.6, post_xy(a), 24)                   # blind socket: the rod length sets the bulkhead height
    for k in range(1, 5):
        a = math.radians(ANG * k)
        m -= cyl(4.0, z0 - 1, z1 + 1, (CX + E * math.cos(a), E * math.sin(a)), 32)
    for a in MOTOR_ANG:                                                              # wire slot under each spin motor
        m -= rbox(a, MOTOR_R - 3.0, MOTOR_R + 3.0, -2.0, 2.0, z0 - 1, z1 + 1)
    for a, sg in ((144.0, 1.0), (216.0, -1.0)):                                       # wires of the two motors that sit over the swept cylinder: a groove in the top face (floor 1.3 thick)
        pts = [motor_xy(a), (-14.95, sg * 14.81), (-14.95, sg * 16.81), (-7.95, sg * 23.81)]  # to a 2 mm drop hole just outside the cylinder's sweep (r 24.7 from its axis)
        for (xa, ya), (xb, yb) in zip(pts[:-1], pts[1:]):
            L = math.hypot(xb - xa, yb - ya); ang = math.degrees(math.atan2(yb - ya, xb - xa))
            m -= box(-0.8, L + 0.8, -0.8, 0.8, z1 - 1.2, z1 + 1.0).rotate([0, 0, ang]).translate([xa, ya, 0])
        m -= cyl(1.0, z0 - 1, z1 + 1, pts[-1], 24)
    for a in TIE_AZ:                                                                 # boss for the M2 heat-set insert of a tie screw
        x, y = tie_xy(a)
        m += cyl(2.4, z1 - 0.01, Z_BOSS, (x, y), 48)
        m -= cyl(1.5, 89.2, Z_BOSS + 1, (x, y), 32) + cyl(1.1, z1 - 0.5, 89.3, (x, y), 24)
    for x, y in hand_screws():                                                       # driver windows over the four hand-base screws (barrel module and cylinder lifted off)
        m -= cyl(3.5, z0 - 1, z1 + 1, (x, y), 40)
    return m



def motor_tube(a):
    """Open rectangular sleeve around a spin N20 (10 mm radial x 12 tangential, +0.1 clearance, 1.4 walls) on the bulkhead."""
    n20 = P["n20"]; hr, ht = n20["h"] / 2 + 0.1, n20["w"] / 2 + 0.1
    r0, r1, t0, t1 = MOTOR_R - hr - 1.4, MOTOR_R + hr + 1.4, -ht - 1.4, ht + 1.4
    z0, z1 = BH[1], Z_TUBE_TOP
    m = rbox(a, r0, r1, t0, t1, z0, z1)
    m -= rbox(a, MOTOR_R - hr, MOTOR_R + hr, -ht, ht, z0 - 1, z1 + 1)
    m += rbox(a, r0 - 1.0, r1 + 1.0, t0 - 1.5, t1 + 1.5, z0, z0 + 1.5) - rbox(a, MOTOR_R - hr, MOTOR_R + hr, -ht, ht, z0 - 1, z0 + 3)   # foot flange
    for sr in (-1, 1):                                                                 # four corner pads: the motor rests on them, 0.8 above the bulkhead (wire slot stays open)
        for st in (-1, 1):
            rc = MOTOR_R + sr * (hr - 0.65); tc = st * (ht - 0.9)                       # 1.5 x 2.0 pad overlapping the wall by 0.2
            m += rbox(a, rc - 0.85, rc + 0.85, tc - 1.1, tc + 1.1, z0, Z_MOTOR_BOT)
    return m


def housing():
    """Lower barrel housing: legs on the bulkhead (open on +x), rear bearing seat, four tie webs to the spin-motor sleeves, the sleeves."""
    z0 = BH[1]; zs = Z_SP0; bi, bo, bw = P["brg"]
    m = sector(12.0, 15.75, 30.0, 150.0, z0, zs + 0.01) + sector(12.0, 15.75, 210.0, 330.0, z0, zs + 0.01)      # open at 180 deg: the central column passes
    m += ring(P["seat_bo"], 15.75, zs, zs + bw)
    for a in MOTOR_ANG:
        m += rbox(a, 14.5, MOTOR_R - 5.2, -3.0, 3.0, zs, zs + bw)                    # tie web seat -> sleeve
        m += motor_tube(a)
    m -= cyl(P["seat_bo"], zs - 1, zs + bw, n=96)
    zt_ = Z_TUBE_TOP
    for a in TIE_AZ:                                                                 # sleeve over the bulkhead boss, then a column up to the tube top, with 2 mm ribs to the nearest sleeve walls
        x, y = tie_xy(a)
        m += cyl(3.9, z0, Z_BOSS + 0.8, (x, y), 48) + cyl(2.4, Z_BOSS, zt_, (x, y), 48)
        for t in _tubes_near(a):
            ca, sa = math.cos(math.radians(-t)), math.sin(math.radians(-t))
            lx, ly = x * ca - y * sa, x * sa + y * ca
            wall = P["n20"]["w"] / 2 + 0.1 + 0.7
            t0, t1 = (wall - 0.3, ly) if ly > 0 else (ly, -(wall - 0.3))
            m += rbox(t, lx - 1.0, lx + 1.0, t0, t1, z0, zt_)
    for a in TIE_AZ:
        x, y = tie_xy(a)
        m -= cyl(2.6, z0 - 1, Z_BOSS + 0.3, (x, y), 48)
        m -= cyl(1.1, z0 - 1, zt_ + 1, (x, y), 24)
    m -= cyl(P["col_r"][1] + 0.7, BH[1] - 1, Z_COL_TOP + 0.5, (CX, 0), 48)                 # keep-out around the stationary column (the 144 / 216 deg motor feet reach it)
    return m


def housing_top():
    """Cage top: plate over the ring gear carrying the front barrel bearing seat and the pinion-bearing seats; ribs down to the spin-motor sleeves."""
    zf = Z_FRONT; bi, bo, bw = P["brg"]; zt = zf + 4.0
    circ = [(0, 0, 17.0)] + [(*motor_xy(a), 8.4) for a in MOTOR_ANG]
    m = hull_circles(circ, zf, zt)
    n20 = P["n20"]
    for a in MOTOR_ANG:
        for ts in (1, -1):
            t0, t1 = (n20["w"] / 2 + 0.1, n20["w"] / 2 + 0.1 + 1.4) if ts > 0 else (-(n20["w"] / 2 + 0.1 + 1.4), -(n20["w"] / 2 + 0.1))
            m += rbox(a, RING_OD / 2 + 0.6, MOTOR_R + n20["h"] / 2 + 1.5, t0, t1, Z_TUBE_TOP, zf + 0.01)
    m -= cyl(P["seat_bo"], zf - 1, zt + 1, n=96)
    for a in MOTOR_ANG:
        x, y = motor_xy(a)
        m -= cyl(P["seat683"], zf - 0.01, zf + 3.0, (x, y), 64) + cyl(1.9, zf - 1, zt + 1, (x, y), 24)
    for a in TIE_AZ:                                                                 # columns carry the clamp load from the cap down to the sleeve columns
        x, y = tie_xy(a)
        m += cyl(2.6, Z_TUBE_TOP, zf + 0.01, (x, y), 48)
        m -= cyl(1.1, Z_TUBE_TOP - 1, zt + 1, (x, y), 24)
    return m


def cap():
    """Star cap: ring (bore r 11.8) with four arms to tabs that carry the M2 x 35 tie screws (heads counterbored flush)."""
    zt = Z_FRONT + 4.0
    m = ring(11.8, 15.75, zt, zt + 1.5)
    for a in TIE_AZ:
        x, y = tie_xy(a)
        m += cyl(3.2, zt, zt + TIE_CAP_T, (x, y), 48) + rbox(a, 14.0, TIE_R, -1.5, 1.5, zt, zt + 1.5)
    for a in TIE_AZ:
        x, y = tie_xy(a)
        m -= cyl(1.1, zt - 1, zt + TIE_CAP_T + 1, (x, y), 24) + cyl(TIE_CB_R, zt + TIE_CAP_T - TIE_CB_D, zt + TIE_CAP_T + 1, (x, y), 32)
    return m


def carriage():
    """Nut + arm, local: push face (arm top, nut top) at z = 0.  Nut ring (screw r + 0.1 .. 3.4) z -5..0 on the cylinder axis, root plate 3 wide through the slits,
    head 5 wide under the flange.  Moves along z (the arm's width in the column slot keeps the nut from turning)."""
    n, t = P["nut_L"], P["arm_t"]
    nut = ring(P["screw_r"] + P["nut_clr"], P["nut_r"], -(n - P["nut_up"]), P["nut_up"], (CX, 0), 48)     # 7.2 long (2.4 above the push face): a 4.4 mm nut tilted under the 10.7 mm off-axis push
    root = box(CX + P["nut_r"] - 0.6, CX + P["arm_head_r0"] + 0.01, -P["arm_w"] / 2, P["arm_w"] / 2, -t, 0)
    head = box(CX + P["arm_head_r0"], CX + P["arm_r1"], -P["arm_head_w"] / 2, P["arm_head_w"] / 2, -t, 0)
    m = nut + root + head
    xm = -P["pm_off"]                                                                           # pull-back magnet pocket in the head's push face, under the flange magnet (station frame)
    return m - cyl(P["pm_d"] / 2 + 0.05, -P["pm_h"] - 0.1, 0.01, (xm, 0.0), 24)


def arm_top(s):
    """Arm push-face height when the fed cartridge is s mm out of its chamber."""
    return ARM_TOP0 + s


# ------------------------------------------------------------------ drive parts
def worm():
    """1-start m1 worm (PD 8, tip OD 10), built toward +y and mirrored to -y: thread y -3..3, collar y 3..6.4 against the motor face, nose y -8..-3 into the 683ZZ."""
    th = (ycyl(5.0, -5.0, 5.0, XW, ZW, 40) + ycyl(3.2, 4.99, Y_SEL - 0.2, XW, ZW, 32) + ycyl(P["n20"]["shaft_r"], -8.8, -4.99, XW, ZW, 24)
          + ycyl(2.1, -5.6, -4.98, XW, ZW, 24))                                        # thread 10 long (6 mm was shorter than the wheel's tooth gaps); shoulder 0.2 off the bearing, collar 0.2 off the motor: 0.4 end play
    bore = ycyl(P["dbore_r"], Y_SEL - P["n20"]["shaft_L"], Y_SEL + 0.1, XW, ZW, 48) - box(XW - 3, XW + 3, Y_SEL - P["n20"]["shaft_L"] - 1, Y_SEL + 1, ZW + P["dbore_flat"], ZW + 3)
    return my(th - bore)


def pinion(a):
    x, y = motor_xy(a)
    m = G.gear_prism(G.gear_poly(P["pin_z"], P["g_m"], x=P["pin_x"], ha=P["g_ha"], tooth_at=a + 180.0 - 180.0 / P["pin_z"], thin=P["g_thin"], center=(x, y)), Z_RGEAR[0], Z_RGEAR[1])
    return m - dbore(P["dbore_r"], Z_RGEAR[0] - 1, Z_RGEAR[1] + 1, (x, y), a)


def n20_body(kind, **kw):
    """Pololu N20 outline + shaft.  kind 'sel' (selector, body toward -y after the mirror, shaft +y), 'feed' (vertical, shaft down to z 0.8), 'z+' (spin: body toward -z from the top face, shaft +z)."""
    n = P["n20"]
    if kind == "sel":
        x, y0 = XW, Y_SEL
        m = my(box(x - n["w"] / 2, x + n["w"] / 2, y0, y0 + n["L_enc"], ZW - n["h"] / 2, ZW + n["h"] / 2) + (ycyl(n["shaft_r"], y0 - n["shaft_L"], y0 + 0.01, x, ZW, 24) - box(x - 3, x + 3, y0 - n["shaft_L"] - 1, y0 + 1, ZW + P["dflat"], ZW + 3)))
    elif kind == "feed":
        body = box(-n["h"] / 2, n["h"] / 2, -n["w"] / 2, n["w"] / 2, FEED_MOTOR_FACE, FEED_MOTOR_FACE + n["L_enc"]).rotate([0, 0, P["feed_az"]]).translate([GB[0], GB[1], 0])
        m = body + (cyl(n["shaft_r"], FEED_MOTOR_FACE - n["shaft_L"], FEED_MOTOR_FACE + 0.01, n=24) - box(P["dflat"], 3, -3, 3, FEED_MOTOR_FACE - n["shaft_L"] - 1, FEED_MOTOR_FACE + 1)).rotate([0, 0, P["feed_az"]]).translate([GB[0], GB[1], 0])
    else:
        a = kw["a"]; x, y = motor_xy(a)
        body = box(-n["h"] / 2, n["h"] / 2, -n["w"] / 2, n["w"] / 2, Z_MOTOR_BOT, Z_MOTOR_TOP).rotate([0, 0, a]).translate([x, y, 0])
        m = body + (cyl(n["shaft_r"], Z_MOTOR_TOP - 0.01, PIN_STUB_TOP, n=24) - box(P["dflat"], 3, -3, 3, Z_MOTOR_TOP - 1, PIN_STUB_TOP + 1)).rotate([0, 0, a]).translate([x, y, 0])
    return m


def bearing_683(x, y, z, axis):
    if axis == "y":
        return my(ycyl(3.5, y[0], y[1], x, z, 32) - ycyl(1.5, y[0] - 1, y[1] + 1, x, z, 16))
    return cyl(3.5, z[0], z[1], (x, y), 32) - cyl(1.5, z[0] - 1, z[1] + 1, (x, y), 16)


Z_COL_TOP = Z_SP0 - 0.3                                        # column top: just under the barrel's rear bearing
Z_SLOT_TOP = ARM_TOP0 + (Z_SP0 - P["z_cyl0"]) + 0.8            # the column slot ends 0.8 above the nut at full stroke
Z_SEAT = (Z_COL_TOP - 3.0, Z_COL_TOP)                           # top bearing 683ZZ seat in the column
Z_COVER = (P["plate_t"], P["plate_t"] + 0.8)
Z_RING_TOP = P["wheel_zc"] - P["wheel_t"] / 2 - 0.2            # thrust ring top, 0.2 under the wheel


def feed_base():
    """One printed part: gear cover (z 3..3.8) over the train, the slotted column with its top bearing seat and nut stop, the wheel's thrust ring (open where the arm
    parks) and the feed motor's pedestal with two cheeks.  Four M2 x 3 screws into the plate."""
    t0, t1 = Z_COVER; cr = P["col_r"]; n20 = P["n20"]
    m = hull_circles([(GA[0], GA[1], 8.9), (GI1[0], GI1[1], 7.4), (GI2[0], GI2[1], 7.4), (GB[0], GB[1], GB_R + 3.0)], t0, t1)
    for sx, sy in FEED_SCREWS:
        m += cyl(2.6, t0, t1, (sx, sy), 24)                                                       # screw ears
    m += ring(cr[0], cr[1], t0, Z_COL_TOP, GA, 64)                                               # the tube
    m += ring(5.3, 6.3, t1 - 0.01, Z_RING_TOP, GA, 48)                                            # thrust ring under the wheel
    m += ring(2.7, cr[0] + 0.01, Z_SEAT[0] - 0.5, Z_SEAT[0], GA, 48) + ring(P["seat683"], cr[0] + 0.01, Z_SEAT[0], Z_SEAT[1], GA, 64)   # lip under the bearing (nut stop) + bearing seat
    ped = box(-n20["h"] / 2 - 1.0, n20["h"] / 2 + 1.0, -n20["w"] / 2 - 1.4, n20["w"] / 2 + 1.4, t1 - 0.01, FEED_MOTOR_FACE)
    for sg in (1, -1):                                                                            # cheeks either side of the motor body
        t_a, t_b = (n20["w"] / 2 + 0.1, n20["w"] / 2 + 1.5) if sg > 0 else (-(n20["w"] / 2 + 1.5), -(n20["w"] / 2 + 0.1))
        ped += box(-n20["h"] / 2 - 1.0, n20["h"] / 2 + 1.0, t_a, t_b, FEED_MOTOR_FACE - 0.01, FEED_MOTOR_FACE + 14.0)
    m += ped.rotate([0, 0, P["feed_az"]]).translate([GB[0], GB[1], 0])
    # cuts: bore (screw + nut), slot for the arm, gap in the thrust ring where the arm parks, top bearing seat + lip, shaft and pin holes, screws
    m -= cyl(cr[0], t0 - 1, t1 + 1, GA, 48)                                                       # the cover leaves the tube bore open (nut travels down to z 2.8)
    m -= my(box(XW - 4.4, XW + 4.4, -11.4, -4.3, t0 - 1, t1 + 1))                                 # clear of the worm tower
    m -= box(CX + 3.0, CX + 6.5, -P["slit_w"] / 2, P["slit_w"] / 2, t0 - 1, Z_SLOT_TOP)           # the arm's slot in the tube
    m -= box(CX + 3.0, CX + 9.0, -3.0, 3.0, t1 - 1, Z_RING_TOP + 1)                               # the arm's gap in the thrust ring
    m -= cyl(1.75, t0 - 1, FEED_MOTOR_FACE + 1, GB, 24)
    for c in (GI1, GI2):
        m -= cyl(P["bore_r"] + 0.02, t0 - 1, t1 + 1, c, 48)
    for sx, sy in FEED_SCREWS:
        m -= cyl(1.1, t0 - 1, t1 + 1, (sx, sy), 16)
    for hx, hy in hand_screws():                                                                  # driver room over the four hand-base screw heads (r 3.2)
        m -= cyl(3.2, t0 - 1, Z_RING_TOP + 1, (hx, hy), 24)
    return m


def _feed_gear(c, z, tooth_at):
    return G.gear_prism(G.gear_poly(z, P["g1_m"], x=P["feed_x"], ha=P["feed_ha"], tooth_at=tooth_at, thin=P["g_thin"], center=c), P["gear_z0"], P["gear_z1"])


# tooth phases on the collinear train (feed axis azimuth feed_az): A tooth toward the first idler, idlers gap/tooth alternately (z10 is even: a tooth at 0 is also at 180), B gap toward the last idler
_FA = P["feed_az"]
_PH = dict(A=_FA, I1=_FA + 180.0 / P["gI_z"], I2=_FA, B=_FA + 180.0 + 180.0 / P["gB_z"])


def feed_screw():
    """Lead screw (2 mm lead, 2-start 1 mm pitch, major dia 4, modelled at the major radius), gear A z10 at the foot, d3 journal into the top bearing."""
    zt = Z_SEAT[0] - 0.3
    m = cyl(P["screw_r"], P["gear_z0"], zt - 0.0, GA, 48) + _feed_gear(GA, P["gA_z"], _PH["A"]) + cyl(1.45, zt - 0.01, Z_SEAT[1] - 0.2, GA, 48)
    return m


def feed_idler(c):
    return _feed_gear(c, P["gI_z"], _PH["I1"] if c == GI1 else _PH["I2"]) - cyl(P["bore_r"], P["gear_z0"] - 1, P["gear_z1"] + 1, c, 64)


def feed_gearB():
    return _feed_gear(GB, P["gB_z"], _PH["B"]) - dbore(P["dbore_r"], P["gear_z0"] - 1, P["gear_z1"] + 3, GB, P["feed_az"])


WORM_PSI = 147.0                                               # thread phase relative to the D flat (deg): centres the wheel's free turn (+-0.75 deg), from toolhand_r2_gearcheck.py


def real_worm(psi=None):
    """Worm with its real 1-start m1 thread (right-hand before the mirror); the thread is clocked by psi against the D flat of the bore."""
    psi = WORM_PSI if psi is None else psi
    R, pitch = G.worm_R(P["wheel_m"], P["worm_pd"] / 2.0, ha=1.0, thin=P["worm_thin"])
    th = G.helical(G.thread_section(R, pitch, 360), -5.0, 5.0, pitch)                    # z axis, rotate to y
    th = th.rotate([-90, 0, 0]).translate([XW, 0, ZW])
    th = th.translate([-XW, 0, -ZW]).rotate([0, psi, 0]).translate([XW, 0, ZW])              # thread phase against the D flat (flat stays at +z)
    rest = ycyl(3.2, 4.99, Y_SEL - 0.2, XW, ZW, 32) + ycyl(P["n20"]["shaft_r"], -8.8, -4.99, XW, ZW, 24) + ycyl(2.1, -5.6, -4.98, XW, ZW, 24)
    bore = ycyl(P["dbore_r"], Y_SEL - P["n20"]["shaft_L"], Y_SEL + 0.1, XW, ZW, 48) - box(XW - 3, XW + 3, Y_SEL - P["n20"]["shaft_L"] - 1, Y_SEL + 1, ZW + P["dbore_flat"], ZW + 3)
    return my(th + rest - bore)


def real_screw():
    """Feed screw with a real 2-start thread (pitch 1.0, lead 2.0, major r 2.5, depth 0.5, crest 0.3)."""
    zt = Z_SEAT[0] - 0.3; z0 = P["gear_z1"]
    core = cyl(P["screw_r"] - 0.5, P["gear_z0"], zt, GA, 48)
    th = G.helical(G.thread_section(G.screw_R(1.0, P["screw_r"], 0.5, 0.3), P["screw_lead"], 180), z0, zt, P["screw_lead"], GA)
    base = _feed_gear(GA, P["gA_z"], _PH["A"]) + cyl(1.45, zt - 0.01, Z_SEAT[1] - 0.2, GA, 48)
    return core + th + base


def real_nut_arm():
    """Carriage with the nut's internal thread (the screw profile offset outward by nut_clr), at the park position."""
    car = carriage()
    n, up = P["nut_L"], P["nut_up"]
    cut = G.helical(G.thread_section(G.screw_R(1.0, P["screw_r"], 0.5, 0.3), P["screw_lead"], 180, dr=P["nut_clr"]), -(n - up) - 0.5, up + 0.5, P["screw_lead"], (CX, 0))
    core = cyl(P["screw_r"] - 0.5 + P["nut_clr"], -(n - up) - 1, up + 1, (CX, 0), 48)
    return (car + ring(P["screw_r"] - 0.5, P["screw_r"] + P["nut_clr"] + 0.01, -(n - up), up, (CX, 0), 48)) - core - cut if False else car - cut


def posts():
    return [cyl(P["post_r"], 1.0, BH[1] - 0.6, post_xy(a), 24) for a in P["post_ang"]]


# ------------------------------------------------------------------ barrel
def spindle():
    zs = Z_SP0; bi, bo, bw = P["brg"]; zf = Z_FRONT
    zr0, zr1 = Z_RGEAR
    root = RING_PD / 2 - 1.25 * P["g_m"]
    m = cyl(P["sp_journal"], zs, zs + bw + 1.0, n=96)
    if LIGHTEN:                                                          # 2 mm shoulder against the bearing, then a thinner tube (outer r 9.8, wall 2.1 over the bore)
        m += cyl(P["spacer_r"], zs + bw, zs + bw + 2.0) + cyl(9.8, zs + bw, zr0 + 1.0)
    else:
        m += cyl(P["spacer_r"], zs + bw, zr0 + 1.0)
    m += G.gear_prism(G.gear_poly(P["ring_z"], P["g_m"], x=P["ring_x"], ha=P["g_ha"], tooth_at=0.0, thin=P["g_thin"]), zr0, zr1)    # real z40 ring gear, a tooth centre at every pinion azimuth (40 = 5 x 8)
    m += cyl(P["spacer_r"], zr1 - 1.0, zf) + cyl(P["sp_journal"], zf - 0.01, zf + bw, n=96)
    z_lip = zs + P["cart_L"] + 0.3
    web_cut = []
    if LIGHTEN:                                                          # ring-gear web pockets r 10.2 .. 13.2, 2 mm deep on both faces (2 mm web left)
        pw = (zr1 - zr0 - 2.0) / 2
        web_cut = [ring(10.2, 13.2, zr0 - 0.01, zr0 + pw), ring(10.2, 13.2, zr1 - pw, zr1 + 0.01)]
    bore = cyl(P["sp_bore"], zs - 1, zf + bw + 1, n=64)                  # open to the front: cartridges are loaded and swapped through the barrel with the lip ring off
    for a in (0.0, 180.0):                                                # bayonet seat of the lip ring: entry slot from the front, then a groove (lug turns 30 deg behind a wall)
        bore += (sector(P["sp_bore"] - 0.1, P["sp_bore"] + 1.0, -10.0, 10.0, z_lip, zf + bw + 1) + sector(P["sp_bore"] - 0.1, P["sp_bore"] + 1.0, -10.0, 45.0, z_lip, z_lip + 1.1)).rotate([0, 0, a])
    for s in (1, -1):
        lo = s * (P["sp_bore"] - P["rib_h"]); rw = P["rib_w"] if s > 0 else P["rib_w2"]
        bore -= box(-rw / 2, rw / 2, min(lo, s * (P["sp_bore"] + 0.5)), max(lo, s * (P["sp_bore"] + 0.5)), zs + 1.5, z_lip + 1)
    bore += mf.Manifold.cylinder(3.0, P["sp_bore"] + 1.5, P["sp_bore"], 64).translate([0, 0, zs - 0.01])      # lead-in cone 3 mm deep, mouth r 9.2 (journal r 10)
    for w in web_cut:
        bore += w
    return m - bore


def lip_ring():
    """Removable front lip (the cartridge flange's hard stop at the end of the stroke): ring r 6.3 .. 7.7, two bayonet lugs turned 30 deg behind the spindle's walls."""
    z_lip = Z_SP0 + P["cart_L"] + 0.3
    m = ring(P["lip_r"], P["sp_bore"] - 0.1, z_lip, Z_FRONT)
    for a in (0.0, 180.0):
        m += sector(P["sp_bore"] - 0.15, P["sp_bore"] + 0.9, 24.0, 40.0, z_lip + 0.1, z_lip + 1.0).rotate([0, 0, a])
    return m


def bearings_barrel():
    bi, bo, bw = P["brg"]
    return [ring(bi, bo, Z_SP0, Z_SP0 + bw, n=96), ring(bi, bo, Z_FRONT, Z_FRONT + bw, n=96)]


def electronics():
    """Controller stack on the plate pads (outlines from the catalogue pages, est. height): Waveshare RP2040-Zero-class board (23.5 x 18 x 3.2, 20 GPIO), four Pololu DRV8874
    single-channel carriers #4035 (15.2 x 17.8 x 3, 2.1 A continuous, 4.4 A peak, current limit set on the VREF pin): spin bank A (3 motors), spin bank B (2 motors),
    selector, feed.  Pololu D24V5F5 5 V buck (13 x 10 x 3) for the logic.  Three layers on the pad; the NW corner (x < 1, y > -22.5) stays below z 12.6.
    Everything stays below z 14 (stored flanges)."""
    t = P["plate_t"] + 0.6
    d = {"hw_mcu": box(-13.0, 10.5, -35.0, -17.0, t, t + 3.2),
         "hw_driver_0": box(11.0, 26.2, -35.0, -17.2, t, t + 3.0),
         "hw_driver_1": box(-13.0, 2.2, -35.0, -17.2, t + 3.4, t + 6.4),
         "hw_driver_2": box(2.6, 17.8, -35.0, -17.2, t + 3.4, t + 6.4),
         "hw_driver_3": box(18.2, 33.0, -35.0, -17.2, t + 3.4, t + 6.4),
         "hw_buck": box(14.0, 27.0, -33.0, -23.0, t + 6.8, t + 9.8)}
    return d


# ------------------------------------------------------------------ assembly
MATERIAL = dict(cf_resin=1.20, steel=7.85, carbon=1.55, bought=None)


def fixed_parts():
    d = {
        "rear_plate": (rear_plate(), "cf_resin", "print"),
        "feed_base": (feed_base(), "cf_resin", "print"),
        "rail": (rail(), "cf_resin", "print"),
        "rail_low": (rail_low(), "cf_resin", "print"),
        "bulkhead": (bulkhead(), "cf_resin", "print"),
        "housing": (housing(), "cf_resin", "print"),
        "housing_top": (housing_top(), "cf_resin", "print"),
        "cap": (cap(), "cf_resin", "print"),
        "worm": (worm(), "cf_resin", "print"),
        "feed_screw": (feed_screw(), "cf_resin", "print"),
        "feed_idler_0": (feed_idler(GI1), "cf_resin", "print"),
        "feed_idler_1": (feed_idler(GI2), "cf_resin", "print"),
        "feed_gear_b": (feed_gearB(), "cf_resin", "print"),
        "hw_motor_sel": (n20_body("sel"), None, "bought"),
        "hw_motor_feed": (n20_body("feed"), None, "bought"),
        "hw_pin_idler_0": (cyl(1.5, 0.3, Z_COVER[1], GI1, 16), "steel", "bought"),
        "hw_pin_idler_1": (cyl(1.5, 0.3, Z_COVER[1], GI2, 16), "steel", "bought"),
        "hw_brg_barrel_rear": (bearings_barrel()[0], None, "bought"),
        "hw_brg_barrel_front": (bearings_barrel()[1], None, "bought"),
        "hw_brg_worm": (bearing_683(XW, (-8.8, -5.8), ZW, "y"), None, "bought"),
        "hw_brg_screw_top": (bearing_683(CX, 0.0, Z_SEAT, "z"), None, "bought"),
    }
    for i, a in enumerate(MOTOR_ANG):
        x, y = motor_xy(a)
        d["hw_motor_spin_%d" % i] = (n20_body("spin", a=a), None, "bought")
        d["pinion_%d" % i] = (pinion(a), "cf_resin", "print")
        d["hw_brg_pinion_%d" % i] = (bearing_683(x, y, (PIN_STUB_TOP - 2.4, PIN_STUB_TOP + 0.6), "z"), None, "bought")
    for nme, m in electronics().items():
        d[nme] = (m, None, "bought")
    for i, r in enumerate(posts()):
        d["hw_post_%d" % i] = (r, "carbon", "bought")
    s_ = Z_FRONT + 4.0 + TIE_CAP_T - TIE_CB_D                                          # tie screw head seat
    for i, a in enumerate(TIE_AZ):
        x, y = tie_xy(a)
        d["hw_tie_%d" % i] = (cyl(1.0, s_ - 35.0, s_, (x, y), 24) + cyl(1.9, s_, s_ + 2.0, (x, y), 32), "steel", "bought")
    return d


_CACHE = {}


def base():
    if not _CACHE:
        _CACHE["fixed"] = fixed_parts()
        _CACHE["cyl"] = cylinder()
        _CACHE["car"] = carriage()
        _CACHE["sp"] = spindle()
        _CACHE["lip"] = lip_ring()
        _CACHE["carts"] = [cartridge(k) for k in range(P["n"])]
        _CACHE["tools"] = [tool(k) for k in range(P["n"])]
    return _CACHE


ARM_PARK_TOP = P["arm_park_top"]


def assembly(phi=0.0, sel=0, s=0.0, spin=0.0, arm=None):
    """phi: cylinder turn (deg) from the position with chamber `sel` at station 0; s: feed position of the cartridge (mm out of its chamber); spin: barrel angle;
    arm: arm push-face height (default: touching the cartridge flange at s, i.e. ARM_TOP0 + s; ARM_PARK_TOP = parked under the wheel for a turn)."""
    B = base(); out = {}
    for n, (m, mat, kind) in B["fixed"].items():
        out[n] = (m, "fixed")
    if spin:                                                                                  # the pinions turn with the ring (ratio ring_z / pin_z, opposite sense): the real teeth stay in mesh
        for i, a_ in enumerate(MOTOR_ANG):
            x_, y_ = motor_xy(a_)
            out["pinion_%d" % i] = (out["pinion_%d" % i][0].translate([-x_, -y_, 0]).rotate([0, 0, -spin * P["ring_z"] / P["pin_z"]]).translate([x_, y_, 0]), "fixed")
    cyl_turn = phi - ANG * sel
    out["cylinder"] = (B["cyl"].translate([-CX, 0, 0]).rotate([0, 0, cyl_turn]).translate([CX, 0, 0]), "cylinder")
    out["carriage"] = (B["car"].translate([0, 0, ARM_TOP0 + s if arm is None else arm]), "carriage")
    out["spindle"] = (B["sp"].rotate([0, 0, spin]), "barrel")
    out["lip_ring"] = (B["lip"].rotate([0, 0, spin]), "barrel")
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


BOUGHT_MASS = {"hw_motor_sel": 10.5, "hw_motor_feed": 10.5, "hw_motor_spin_0": 9.5, "hw_motor_spin_1": 9.5, "hw_motor_spin_2": 9.5, "hw_motor_spin_3": 9.5, "hw_motor_spin_4": 9.5,
               "hw_brg_barrel_rear": 5.0, "hw_brg_barrel_front": 5.0, "hw_brg_worm": 0.5, "hw_brg_screw_top": 0.5,
               "hw_brg_pinion_0": 0.5, "hw_brg_pinion_1": 0.5, "hw_brg_pinion_2": 0.5, "hw_brg_pinion_3": 0.5, "hw_pin_idler_0": 0.2, "hw_pin_idler_1": 0.2,
               "hw_mcu": 3.0, "hw_driver_0": 0.9, "hw_driver_1": 0.9, "hw_driver_2": 0.9, "hw_driver_3": 0.9, "hw_buck": 0.6}


def part_table():
    B = base(); rows = []
    for n, (m, mat, kind) in B["fixed"].items():
        v = m.volume() / 1000.0
        mass = BOUGHT_MASS.get(n, v * MATERIAL[mat] if mat else 0.0)
        rows.append(dict(part=n, kind=kind, material=mat or "bought", volume_cm3=round(v, 2), mass_g=round(mass, 2)))
    for n, m in (("cylinder", B["cyl"]), ("carriage", B["car"]), ("spindle", B["sp"]), ("lip_ring", B["lip"])):
        v = m.volume() / 1000.0
        rows.append(dict(part=n, kind="print", material="cf_resin", volume_cm3=round(v, 2), mass_g=round(v * 1.20, 2)))
    for k in range(P["n"]):
        v = B["carts"][k].volume() / 1000.0
        rows.append(dict(part="cartridge%d" % k, kind="print", material="cf_resin", volume_cm3=round(v, 2), mass_g=round(v * 1.20, 2)))
        rows.append(dict(part="tool%d: %s" % (k, TOOLS[k][0]), kind="bought", material="bought", volume_cm3=0.0, mass_g=TOOLS[k][1]))
    for nm, g in (("magnets: five 6x3 N52 (cartridge hex-floor pockets, spare-bit pickup) + nine 3x1.5 N52 (arm head, five flanges, cylinder home, barrel 0, arm park); polarity marked, CA gel (est.)", 3.9),
                  ("hall sensors x5 (cylinder home, barrel 0, arm park, arm top, cartridge seated; DRV5032 or A3144 class, to be placed: NOT in the CAD yet) + 30 AWG wire (est.)", 2.5),
                  ("12 V rail: 220 uF polymer + 0.1 uF at each of 7 motors + TVS + 5 A fast PTC (est.)", 3.0),
                  ("wiring: 20 AWG 12 V / GND from the coupler pads, 28 AWG signals, JST SH pigtails, heat shrink (est.)", 4.0),
                  ("fasteners: 4 x M3x8 DIN 7991 hand base, 4 x M2x3 thread-forming feed base, 4 x M2x35 DIN 912 tie screws are modelled; also 4 x M2 heat-set inserts (OD 3.2) in the bulkhead bosses (est.)", 3.0)):
        rows.append(dict(part=nm, kind="bought", material="bought", volume_cm3=0.0, mass_g=g))
    return rows


def export(d=os.path.join(HERE, "toolhand_r2_stl")):
    import trimesh
    os.makedirs(d, exist_ok=True)
    B = base(); files = []
    items = [(n, m) for n, (m, mat, kind) in B["fixed"].items() if kind == "print"]
    items = [(n, m) for n, m in items if n not in ("worm", "feed_screw")]
    items += [("cylinder", cylinder(real=True)), ("nut_arm", real_nut_arm().translate([0, 0, ARM_PARK_TOP])), ("worm", real_worm()), ("feed_screw", real_screw()),
              ("spindle", B["sp"]), ("lip_ring", B["lip"]), ("cartridge_x5", B["carts"][0])]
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
