"""Cephalo-0 body: builds every solid of the body zone (mast, motors, hubs, ties, bearings, slip-ring drums, sensors, locks,
fixed deck, steering stage, pack, avionics) plus the three shell parts, from the CAD of cephalo3/cephalo0.
Owners: F fixed body, A rotor A (cap), B rotor B (band), MX the X carriage group, MY the Y carriage group (pack, tray).
Run: python3 body_design.py   -> stl/*.stl, out/parts_list.csv, out/parts_table.json
"""
import os, sys, math, json, csv
import numpy as np
import manifold3d as mf
import trimesh
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from body_params import *
import cephalo3_mockup as C

SEGS = 96
Z_AXIS = np.array([0., 0., 1.])


# ------------------------------------------------------------------ primitives
def cyl(r, z0, z1, n=SEGS, c=(0, 0)):
    return mf.Manifold.cylinder(z1 - z0, r, r, n).translate([c[0], c[1], z0])

def tube(ro, ri, z0, z1, n=SEGS, c=(0, 0)):
    return cyl(ro, z0, z1, n, c) - cyl(ri, z0 - 1, z1 + 1, n, c)

def box(x0, x1, y0, y1, z0, z1):
    return mf.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])

def rotz(m, deg):
    return m.rotate([0, 0, deg])

def revolve_poly(pts, n=SEGS):
    """pts: (r, z) polygon -> solid of revolution about z."""
    cs = mf.CrossSection([[tuple(map(float, p)) for p in pts]])
    if cs.area() <= 0: cs = mf.CrossSection([[tuple(map(float, p)) for p in pts[::-1]]])
    return mf.Manifold.revolve(cs, n)

def radial_bar(az_deg, r0, r1, w, z0, z1):
    """bar along azimuth az from radius r0 to r1, width w, z0..z1"""
    return rotz(box(r0, r1, -w / 2, w / 2, z0, z1), az_deg)

def to_trimesh(m):
    me = m.to_mesh()
    return trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts), process=False)


class Part:
    def __init__(self, name, owner, mat, solid=None, mass_g=None, bought=False, prov="", note="", point=None, rho_eff=None, fn=None, shellwall=False):
        self.shellwall = shellwall
        self.name, self.owner, self.mat, self.solid = name, owner, mat, solid
        self.mass_g_in, self.bought, self.prov, self.note = mass_g, bought, prov, note
        self.point = point      # lumped mass: (x, y, z) mm, no solid
        self.rho_eff = rho_eff
        self.fn = fn or name
        self._props = None

    def props(self):
        """mass g, centre of mass (mm), inertia tensor about the CoM (g mm2) in the world frame"""
        if self._props is not None: return self._props
        if self.solid is None:
            self._props = (self.mass_g_in, np.array(self.point, float), np.zeros((3, 3)), 0.0); return self._props
        tm = to_trimesh(self.solid)
        V = tm.volume                                  # mm3
        if V <= 0: raise ValueError(f"part {self.name} has non-positive volume")
        rho = (RHO[self.mat] if self.mat in RHO else self.rho_eff)   # g/cm3
        m = self.mass_g_in if self.mass_g_in is not None else V * rho * 1e-3
        dens = m / V                                   # g/mm3 (effective)
        tm.density = dens
        com = np.array(tm.center_mass)
        I = np.array(tm.moment_inertia)                 # about the CoM, for density dens, g mm2
        self._props = (m, com, I, V)
        return self._props


# ------------------------------------------------------------------ shell (1.2 mm PETG) from the CAD slots
def build_shell():
    P = C.P
    sph = mf.Manifold.sphere(R, 128)
    inner = mf.Manifold.sphere(R - WALL, 128)
    cut, grown = mf.Manifold(), mf.Manifold()
    for k in range(P["n_arms"]):
        Pa = C.arm_p(P, C.group_of(P, k))
        cut += C.place(C.slot_cutter(Pa), k, P)
        grown += C.place(C.slot_cutter(dict(Pa, slot_gap=P["slot_gap"] + WALL)), k, P)
    skin = (sph - inner) - cut
    liner = (grown - cut) ^ sph                         # the slot tub: floor and side walls, 1.2 mm
    shell = skin + liner
    # eye pocket (upper body) and pole hole (cap)
    eye, pocket = C.eye_solid(C.arm_p(P, 0))
    shell = shell - pocket
    g = SEAM_GAP_DEG / 2
    s0, s1 = SEAM_PHI
    cap = (shell ^ C.wedge(s0 - g)) - cyl(15.0, -R - 1, -R + 14)
    band = (shell ^ C.wedge(s1 - g)) - C.wedge(s0 + g)
    upper = shell - C.wedge(s1 + g)
    return dict(cap=cap, band=band, upper=upper, eye=eye, cut=cut, grown=grown, pocket_cut=pocket)


def seam_ring(phi_deg, side, h=3.0, t=3.0):
    """Stiffening ring just inside the shell at a seam, on the given side (+1 above, -1 below)."""
    a = math.radians(phi_deg); rho = (R - WALL) * math.sin(a); z = -(R - WALL) * math.cos(a)
    z0 = z if side > 0 else z - h
    return tube(rho, rho - t, z0 + (0.4 * side if side > 0 else -0.4), z0 + h + (0.4 * side if side > 0 else -0.4), n=128) if False else \
        revolve_poly([(rho - t, z), (rho + 0.2, z), (rho + 0.2, z + side * h), (rho - t, z + side * h)], 128)


# ------------------------------------------------------------------ build all parts
def rotor_stack(owner, z0, az_tie):
    """The rotor's drive stack for tie plane z0: plate, bell, bearings, boss, board, encoder magnet.  Returns parts."""
    M, S = MOTOR, STACK
    n = "A" if owner == "A" else "B"
    P = []
    # plate with tie lugs: disc r=36, hole for the mast, two lugs on the tie axis; B has long bars out to 74
    plate = cyl(S["plate_r"], z0 - 2, z0 + 2) - cyl(S["plate_hole_r"], z0 - 3, z0 + 3)
    if owner == "A":
        plate += radial_bar(az_tie, 30, 38.5, 14, z0 - 2, z0 + 2) + radial_bar(az_tie + 180, 30, 38.5, 14, z0 - 2, z0 + 2)
        pin_r = 35.0
    else:
        plate += radial_bar(az_tie, 30, 70.0, 14, z0 - 2, z0 + 2) + radial_bar(az_tie + 180, 30, 70.0, 14, z0 - 2, z0 + 2)
        pin_r = 66.0
    for s in (0, 180):
        plate -= cyl(2.6, z0 - 3, z0 + 3, 24, (pin_r * math.cos(math.radians(az_tie + s)), pin_r * math.sin(math.radians(az_tie + s))))
    P.append(Part(f"hub_plate_{n}", owner, "Al", plate, prov="[CAD] solid, 6061 [recall], 4 mm", note="tie plate: carries the blade pull of its two arms across the rotor; bell bolts to its underside"))
    # lock hole in plate B rim? (B lock is on the sleeve flange, see below)
    # bell: face + skirt
    face = cyl(40.0, z0 - 5, z0 - 2) - cyl(16.5, z0 - 6, z0 - 1)
    skirt = tube(40.0, 35.0, z0 - 36.0, z0 - 5)
    bell = face + skirt
    m_bell = M["mass_g"] * (1 - M["stator_frac"])
    P.append(Part(f"motor_{n}_bell", owner, "Al", bell, mass_g=m_bell, bought=True, rho_eff=None,
                  prov=f"[web] RO80 352 g total; bell share {1-M['stator_frac']:.2f} [assumed]; OD 80 [assumed]", note="outer rotor with magnets"))
    # stator + sleeve
    stator = tube(M["stator_OD"] / 2, M["stator_ID"] / 2, z0 - 34.0, z0 - 14.5)
    P.append(Part(f"motor_{n}_stator", "F", "Al", stator, mass_g=M["mass_g"] * M["stator_frac"], bought=True, rho_eff=None,
                  prov="[web] mass; stator OD/ID/height [assumed]", note="laminations and windings, press fit on the sleeve"))
    sleeve = tube(S["sleeve_ro"], S["sleeve_ri"], z0 - 38, z0 - 13.5) + tube(26.0, S["sleeve_ri"], z0 - 13.5, z0 - 12.0)
    P.append(Part(f"stator_sleeve_{n}", "F", "Al", sleeve, prov="[CAD] solid, 6061", note="carries the stator on the mast, flange carries the encoder board"))
    # encoder: sensor board fixed, ring magnet on the bell face underside
    sens = box(21, 33, -4, 4, z0 - 12.0, z0 - 10.4)
    P.append(Part(f"encoder_board_{n}", "F", "FR4", sens, mass_g=2.0, bought=True, prov="[assumed] AS5047P-class chip [web: 14-bit SPI/ABI/UVW, parts_candidates.md]", note="rotor angle sensor, reads the ring magnet 1.5 mm above"))
    ring = tube(S["mag_ring"][1], S["mag_ring"][0], z0 - 5 - S["mag_ring"][2], z0 - 5)
    P.append(Part(f"encoder_magnet_{n}", owner, "NdFeB", ring, prov="[assumed] 28-pole ring magnet, OD 60, ID 48, 3.9 mm; one index pellet", note="multi-pole ring on the bell face underside"))
    # bearings: two 61806-class pairs; inner ring fixed, outer ring rotating
    b = S["brg"]; z1 = z0 + 2
    for i in range(2):
        zb = z1 + i * b["B"]
        P.append(Part(f"bearing_{n}{i+1}_inner", "F", "steel", tube(17.4, 15.0, zb, zb + b["B"]), mass_g=b["mass_g"] * 0.4, bought=True, prov="[recall] 61806-2RS class, mass [assumed] 22 g", note="inner ring on the mast"))
        P.append(Part(f"bearing_{n}{i+1}_outer", owner, "steel", tube(21.0, 17.6, zb, zb + b["B"]), mass_g=b["mass_g"] * 0.6, bought=True, prov="[recall] 61806-2RS class", note="outer ring and balls in the boss"))
    boss = tube(S["boss_ro"], S["boss_ri"], z0 + 2, z0 + 2 + S["boss_h"]) + tube(S["boss_flange_r"], S["boss_ri"], z0 + 2, z0 + 2 + S["boss_flange_t"])
    P.append(Part(f"hub_boss_{n}", owner, "Al", boss, prov="[CAD] solid, 6061", note="bearing housing, bolted to the plate"))
    # rotor electronics board (ring PCB around the boss)
    board = tube(36.0, 26.0, z0 + 4, z0 + 8)
    P.append(Part(f"rotor_board_{n}", owner, "FR4", board, mass_g=30.0, bought=True, prov="[assumed] 30 g: buck, MCU, RS-485, lock driver; PCB ring OD 72, ID 52, 4 mm with parts", note="rotor-side electronics, 190 g centrifugal at r = 36 mm"))
    return P


STAGE_AZ = 45.0           # the slides run along the deck diagonals: X' at az 45 deg, Y' at az 135 deg (pocket-free directions)
CRANK = dict(r=40.0, travel=30.0, pin_d=6.0, slot_w=6.2)   # scotch yoke: crank pin in a slot across the driven part [assumed]
CRANK["theta_max_deg"] = math.degrees(math.asin(CRANK["travel"] / CRANK["r"]))
XC = (0.0, 112.0)         # X' crank axis in the stage frame; neutral crank points -y', pin x' = 40 sin(thx), pin y' = 112 - 40 cos(thx)
YC = (-50.0, 0.0)         # Y' crank axis in the stage frame; neutral crank points +x', pin y' = 40 sin(thy), pin x' = -50 + 40 cos(thy)
ZR = 12.0                 # X' rod axis height (deck top 9 + 3)
ZY = 26.0                 # Y' rod axis height
Z_CARR = (16.5, 18.5)     # X' carriage plate (above the pocket cone z = 0.174 u at the plate corners, u = 93 mm)
Z_TRAY = (29.5, 31.5)     # tray plate
Z_CX = (18.8, 20.8)       # X' crank arm
Z_CY = (20.2, 22.2)       # Y' crank arm
Z_SERVO_X0 = 21.5         # bottom of servo X' (horn side down)
Z_PLATE_Y = (9.0, 11.0)   # clamp plate of servo Y' on the deck
Z_SERVO_Y1 = 20.0         # top of servo Y' (horn up): its ears sit on the clamp plate, ear plane 9 mm below the top [assumed]
SLOT_X = (68.8, 88.8)     # X' yoke slot, y' extent in the carriage tab
SLOT_Y = (-56.7, 23.1)    # Y' yoke slot, x' extent in the tray plate (79.8 mm long)
XRODS = 62.5; XROD_Y = 44.0; YRODS = 66.0; YROD_X = 30.0

def crank_solid(which, theta_deg):
    """Crank arm (10 x 2 mm bar, 40 mm between the shaft and the 6 mm pin) in the stage frame, turned by theta."""
    r = CRANK["r"]; pd = CRANK["pin_d"] / 2
    if which == "X":
        arm = box(-5.0, 5.0, -r - 5.0, 5.0, Z_CX[0], Z_CX[1]) + cyl(pd, Z_CARR[0] + 0.1, Z_CX[1], 24, (0, -r))
        arm = arm.rotate([0, 0, theta_deg]).translate([XC[0], XC[1], 0])       # +theta swings the pin toward +x'
        return arm.rotate([0, 0, 180.0]).translate([2 * XC[0], 2 * XC[1], 0]) if False else arm
    arm = box(-5.0, r + 5.0, -5.0, 5.0, Z_CY[0], Z_CY[1]) + cyl(pd, Z_CY[0], Z_TRAY[1] - 0.2, 24, (r, 0))
    return arm.rotate([0, 0, theta_deg]).translate([YC[0], YC[1], 0])

def stage_parts(zd1):
    """Cross-slide on the deck, built in the stage frame (X' along +x, Y' along +y) and rotated by STAGE_AZ.
    X' carriage on two 4 mm rods fixed to the deck, driven by servo X' (fixed) through a crank pin in a slot across the
    carriage tab.  The Y' tray rides on two 4 mm rods on the carriage, driven by servo Y' (fixed, hangs through the -x'
    outrigger) through a crank pin in a slot along x' in the tray plate; that slot is 80 mm long so the tray can follow
    the carriage while the servo stays on the deck."""
    parts = []
    rot = lambda m: m.rotate([0, 0, STAGE_AZ])
    zr = ZR
    def add(name, owner, mat, solid, **kw):
        parts.append(Part(name, owner, mat, rot(solid), **kw))
    xr = XRODS
    for k, ys in enumerate((-XROD_Y, XROD_Y)):
        rod = mf.Manifold.cylinder(2 * xr, 2.0, 2.0, 24).rotate([0, 90, 0]).translate([-xr, ys, zr])
        add(f"x_rod_{k}", "F", "steel", rod, prov="[assumed] 4 mm hardened rod, 125 mm", note="X' guide rod")
        for e, xe in (("a", -xr), ("b", xr - 6.0)):
            add(f"x_post_{k}_{e}", "F", "Al", box(xe, xe + 6, ys - 4, ys + 4, zd1, zr + 4) - rod, prov="[assumed]", note="rod holder")
    carr = box(-36, 36, -66, 66, Z_CARR[0], Z_CARR[1]) + box(-8, 8, 66, 92, Z_CARR[0], Z_CARR[1]) - box(-3.1, 3.1, SLOT_X[0], SLOT_X[1], Z_CARR[0] - 1, Z_CARR[1] + 1) - box(-36.5, -7.0, -35.7, 10.5, Z_CARR[0] - 1, Z_CARR[1] + 1)
    add("x_carriage_plate", "MX", "Al", carr, prov="[assumed] 2 mm 6061 plate 72 x 132 with a tab, the crank slot (6.2 x 20 mm) and a notch where servo Y' passes", note="X' carriage")
    for sx in (-1, 1):
        for k, ys in enumerate((-XROD_Y, XROD_Y)):
            bore = mf.Manifold.cylinder(2 * xr, 2.1, 2.1, 24).rotate([0, 90, 0]).translate([-xr, ys, zr])
            add(f"x_bush_{int(sx)}_{k}", "MX", "PETG", box(sx * 20 - 6, sx * 20 + 6, ys - 5, ys + 5, zr - 3.0, Z_CARR[0]) - bore, mass_g=3.0, bought=True, prov="[assumed] plain bushing 3 g, 12 mm long, bore 4.2 mm on the 4 mm rod", note="X' bushing")
    zy = ZY
    for k, xs in enumerate((-YROD_X, YROD_X)):
        yrod = mf.Manifold.cylinder(2 * YRODS, 2.0, 2.0, 24).rotate([-90, 0, 0]).translate([xs, -YRODS, zy])
        add(f"y_rod_{k}", "MX", "steel", yrod, prov="[assumed] 4 mm rod, 132 mm", note="Y' guide rod on the X' carriage")
        for sy in (-1, 1):
            y0, y1 = (60.5, 66.0) if sy > 0 else (-66.0, -60.5)
            add(f"y_post_{k}_{int(sy)}", "MX", "Al", box(xs - 5, xs + 5, y0, y1, Z_CARR[1], zy + 4) - yrod, prov="[assumed]", note="Y' rod holder")
    tray_z0 = Z_TRAY[0]
    tray = box(-70, 70, -25, 25, *Z_TRAY) - box(SLOT_Y[0], SLOT_Y[1], -3.1, 3.1, Z_TRAY[0] - 1, Z_TRAY[1] + 1)
    add("tray", "MY", "Al", tray, prov="[assumed] 2 mm 6061 plate 140 x 50 with the 80 mm crank slot (6.2 mm wide)", note="pack tray")
    for k, xs in enumerate((-YROD_X, YROD_X)):
        yrod = mf.Manifold.cylinder(2 * YRODS, 2.0, 2.0, 24).rotate([-90, 0, 0]).translate([xs, -YRODS, zy])
        for sy in (-1, 1):
            add(f"y_bush_{k}_{int(sy)}", "MY", "PETG", box(xs - 5, xs + 5, sy * 20 - 6, sy * 20 + 6, zy - 3.0, tray_z0) - yrod, mass_g=3.0, bought=True, prov="[assumed] 12 mm plain bushing", note="Y' bushing")
    pk = PACK["size"]; zp0 = Z_TRAY[1]
    add("pack", "MY", "PETG", box(-pk[0] / 2, pk[0] / 2, -pk[1] / 2, pk[1] / 2, zp0, zp0 + pk[2]), mass_g=PACK["mass_g"], bought=True,
        prov="[calc] 80 Wh 8S1P LiPo scaled from HRB 6S 4000 mAh 590 g 135x42x49 [web]; shape [assumed]", note="moving mass")
    sv = SERVO["dims"]
    # servo X': fixed, horn down, 45.2 long along +x' from the shaft end, on a riser under its far end
    add("servo_X", "F", "Al", box(XC[0] - 10.0, XC[0] - 10.0 + sv[0], XC[1] - sv[1] / 2, XC[1] + sv[1] / 2, Z_SERVO_X0, Z_SERVO_X0 + sv[2]), mass_g=SERVO["mass_g"], bought=True,
        prov="[repo servos.py] STS3215 55 g 45.2x24.7x35; shaft 10 mm from one end [assumed]", note="X' steering servo, horn down")
    add("servo_X_riser", "F", "Al", box(22.0, XC[0] - 10.0 + sv[0], XC[1] - 10, XC[1] + 10, zd1, Z_SERVO_X0), prov="[assumed] riser block under the servo far end", note="servo X' riser")
    # servo Y': fixed, horn up, hangs through the deck on the -x' diagonal, body long axis along y' (tangential), shaft 10 mm from the +y' end
    yx0, yx1, yy0, yy1 = YC[0] - sv[1] / 2, YC[0] + sv[1] / 2, -sv[0] + 10.0, 10.0
    add("servo_Y", "F", "Al", box(yx0, yx1, yy0, yy1, Z_SERVO_Y1 - sv[2], Z_SERVO_Y1), mass_g=SERVO["mass_g"], bought=True,
        prov="[repo servos.py] STS3215 55 g 45.2x24.7x35; shaft 10 mm from one end, ear plane 9 mm below the top [assumed]", note="Y' steering servo, horn up, hangs through the deck")
    plate = box(-70.0, -30.0, -38.0, 14.0, *Z_PLATE_Y) - box(yx0 - 0.3, yx1 + 0.3, yy0 - 0.3, yy1 + 0.3, Z_PLATE_Y[0] - 1, Z_PLATE_Y[1] + 1)
    add("servo_Y_plate", "F", "Al", plate, prov="[assumed] 2 mm 6061 ear plate on the deck", note="servo Y' ear plate")
    # cranks at the neutral pose (owners CX, CY: they turn on the servo shafts)
    parts.append(Part("crank_X", "CX", "Al", rot(crank_solid("X", 0.0)), prov="[assumed] 10 x 2 mm Al bar, 40 mm radius, 6 mm pin", note="X' crank, neutral pose"))
    parts.append(Part("crank_Y", "CY", "Al", rot(crank_solid("Y", 0.0)), prov="[assumed] 10 x 2 mm Al bar, 40 mm radius, 6 mm pin", note="Y' crank, neutral pose"))
    return parts


BD_STAGE_AZ = STAGE_AZ

def build(shell=None):
    S = STACK
    parts = []
    sh = shell or build_shell()
    # ---- shells
    parts.append(Part("shell_cap", "A", "PETG", sh["cap"], prov="[CAD] slots, 1.2 mm wall [task], PETG 1.27", note="cap shell, rotor A"))
    parts.append(Part("shell_band", "B", "PETG", sh["band"], prov="[CAD]", note="band shell, rotor B"))
    parts.append(Part("shell_upper", "F", "PETG", sh["upper"], prov="[CAD]", note="fixed upper shell with the eye pocket"))
    parts.append(Part("eye_lens", "F", "PC", sh["eye"], prov="[CAD] oval lens 6x27x50, polycarbonate [recall]", note="eye window"))
    # seam rings (stiffeners just inside the shell edges), broken by the slots
    s0, s1 = SEAM_PHI; g = SEAM_GAP_DEG / 2
    cuts = sh["grown"]
    def ring_at(phi, side):
        rg = seam_ring(phi + side * (-g if side > 0 else g) * 0, side) if False else None
    for nm, owner, phi, side in (("cap_rim", "A", s0 - g, -1), ("band_lower_rim", "B", s0 + g, +1), ("band_upper_rim", "B", s1 - g, -1), ("upper_lower_rim", "F", s1 + g, +1)):
        a = math.radians(phi)
        pr = lambda rr: np.array([rr * math.sin(a), -rr * math.cos(a)])
        tang = np.array([math.cos(a), math.sin(a)])       # along the meridian, away from the pole
        A_, B_ = pr(R - WALL + 0.3), pr(R - WALL - 3.5)
        off = tang * side * 3.0
        r = revolve_poly([tuple(A_), tuple(B_), tuple(B_ + off), tuple(A_ + off)], 128) - cuts
        parts.append(Part(f"seam_{nm}", owner, "PETG", r, prov="[calc] 3.5x3 mm ring inside the seam edge, along the seam cone", note="rim stiffener (shell wall)", shellwall=True))
    # ---- mast
    parts.append(Part("mast", "F", "Al", tube(S["mast_ro"], S["mast_ri"], -144, 9.0), prov="[CAD] solid, OD 30 ID 24 6061 [calc/assumed]", note="hollow mast: wires and the down-looking sensors"))
    # ---- rotor stacks
    parts += rotor_stack("A", Z_TIE_A, 0.0)
    parts += rotor_stack("B", Z_TIE_B, 90.0)
    # ---- rotor A structure: cone, pole disc, drum sleeve
    # rotor A: four spokes on the cone line (inside phi < 25 deg, pocket-free) from the plate rim to the cap pole zone
    for k in range(4):
        az = 45 + 90 * k
        ang = math.atan2(60.0 - 36.2, (Z_TIE_A - 2) - (-134.0))       # spoke slope from the vertical
        L = math.hypot(60.0 - 36.2, (Z_TIE_A - 2) + 134.0)
        sp = box(-L / 2, L / 2, -7.0, 7.0, -1.0, 1.0)                  # flat bar 14 x 2, lies along x
        sp = sp.rotate([0, math.degrees(math.atan2((Z_TIE_A - 2) + 134.0, 60.0 - 36.2)), 0])
        # position its centre at the midpoint of the line, rotate to azimuth
        mid = ((36.2 + 60.0) / 2, ((Z_TIE_A - 2) + (-134.0)) / 2)
        sp = rotz(sp.translate([mid[0], 0, mid[1]]), az)
        parts.append(Part(f"spoke_A{k}", "A", "CFRP", sp, prov="[CAD] 14x2 CFRP bar on the cone line, inside phi < 25 deg (pocket-free)", note="torque path from the plate to the cap pole zone"))
    z_pole = -R + 3.5
    notch_cs = mf.CrossSection([[(14.0, -3.6), (14.6, -3.6), (16.5, -2.1), (24.0, -2.1), (24.0, 2.1), (16.5, 2.1), (14.6, 3.6), (14.0, 3.6)]])   # 4.2 mm notch, 1.5 mm lead-in on the bore side
    notch = rotz(notch_cs.extrude(4.0).translate([0, 0, -147.0]), 90)
    pole = tube(26.0, 15.0, -146.0, -144.0) - notch
    parts.append(Part("pole_disc_A", "A", "Al", pole, prov="[CAD] 2 mm 6061", note="carries the drum sleeve, bonded to the cap pole; central hole for the sensor"))
    D = S["drum"]
    parts.append(Part("drum_sleeve_A", "A", "PETG", tube(D["sleeve_ro"], D["ring_r"], -144.0, -144.0 + D["L"]), mass_g=35.0, bought=True, prov="[assumed] 8 gold rings, ID 48, OD 56, 16 mm; 35 g", note="rotating half of slip ring A"))
    parts.append(Part("brush_carrier_A", "F", "Al", tube(D["brush_ro"], 15.0, -143.0, -130.0), mass_g=25.0, bought=True, prov="[assumed] 8 brush pairs on a clamp ring, 25 g", note="fixed half of slip ring A"))
    # B drum: sleeve above boss, carrier on mast
    zb_top = Z_TIE_B + 2 + S["boss_h"]
    parts.append(Part("drum_sleeve_B", "B", "PETG", tube(D["sleeve_ro"], D["ring_r"], zb_top, zb_top + D["L"]), mass_g=35.0, bought=True, prov="[assumed] same as A", note="rotating half of slip ring B"))
    parts.append(Part("brush_carrier_B", "F", "Al", tube(D["brush_ro"], 15.0, zb_top + 1.0, zb_top + 1.0 + 13.0), mass_g=25.0, bought=True, prov="[assumed]", note="fixed half of slip ring B"))
    # B: spokes, band ring
    zB = Z_TIE_B
    for k in range(4):
        parts.append(Part(f"spoke_B{k}", "B", "CFRP", radial_bar(45 + 90 * k, 34.0, 143.0, 12.0, zB - 1.5, zB + 1.5), prov="[CAD] 12x3 CFRP bar on the diagonal, pocket-free", note="carries the band shell and its inertia loads"))
    a = math.radians(math.degrees(math.acos(-0.0)))  # placeholder
    rb = math.sqrt((R - WALL) ** 2 - zB ** 2)
    parts.append(Part("band_ring_B", "B", "PETG", tube(rb - 0.8, rb - 3.8, zB - 1.5, zB + 1.5) - sh["grown"], prov="[calc] 3x4 mm ring inside the band at the hub plane, broken at the four slots", note="spoke anchor ring (shell wall stiffener)", shellwall=True))
    # ---- locks: A radial pin at the pole (nose), B axial pin from the deck into the drum sleeve flange
    nose = tube(14.6, 10.0, -147.0, -144.0) - rotz(box(9.0, 16.0, -2.1, 2.1, -148.0, -143.0), 90)      # radial slot for the pin
    parts.append(Part("lock_nose_A", "F", "Al", nose, mass_g=6.0, bought=False, prov="[CAD] ring r 10..15 under the mast end, holds the solenoid and the pin, slotted for the pin", note="park lock A body"))
    pinA = rotz(box(11.0, 22.0, -2.0, 2.0, -146.0, -142.0), 90)
    parts.append(Part("lock_pin_A", "F", "steel", pinA, prov="[assumed] 4 x 4 mm steel pin, 11 mm long, radial; the tip reaches r 22 in the notch (5.5 mm of straight wall)", note="park lock A pin (engaged position); retracts 9 mm toward the axis"))
    parts.append(Part("lock_solenoid_A", "F", "steel", cyl(4.0, -146.5, -141.5, 24, (0, -8.0)), mass_g=6.0, bought=True, prov="[assumed] 8 mm push-pull solenoid, 6 g", note="pulls the pin back, spring pushes it in (fail locked)"))
    zf0 = zb_top + D["L"]; zl = zf0 + 4.75; zc = zf0 + 2.35                   # flange z 1.75 .. 6.5; hole axis at z 4.1 (deck underside is z 7)
    hole = cyl(2.1, 0.0, 12.0, 24).rotate([-90, 0, 0]).translate([0, 23.0, zc])       # radial hole along +y through the 10 mm wall
    csk = mf.Manifold.cylinder(1.6, 2.1, 3.7, 24).rotate([-90, 0, 0]).translate([0, 32.5, zc])    # 1.5 mm countersink on the outer face (wide end at y 34.1)
    flangeB = tube(34.0, 24.0, zf0, zl) - hole - csk
    parts.append(Part("drum_flange_B", "B", "Al", flangeB, prov="[CAD] 4.75 mm ring on top of sleeve B, carries the lock hole (radial, +y)", note="park lock B target"))
    pin = cyl(2.0, 0.0, 24.8, 24).rotate([-90, 0, 0]).translate([0, 25.0, zc])         # y 25 .. 49.8, engaged
    parts.append(Part("lock_pin_B", "F", "steel", pin, prov="[assumed] 4 mm pin, radial, engaged 9 mm in the flange hole", note="park lock B pin; retracts 10 mm toward +y"))
    parts.append(Part("lock_servo_B", "F", "Al", box(-6.0, 6.0, 50.0, 73.0, zc - 14.0, zc + 2.8), mass_g=9.0, bought=True, prov="[assumed] 9 g micro servo 23x12x17 under the deck, linear arm", note="retracts pin B, spring pushes it in"))
    # ---- down-looking sensor in the mast bottom
    parts.append(Part("flow_tof_board", "F", "FR4", cyl(10.0, -143.0, -139.0), mass_g=8.0, bought=True, prov="[assumed] optical flow + ToF module, 20 mm, looks down through the pole hole", note="flow and range sensors"))
    # ---- deck and outriggers
    zd0, zd1 = 7.0, 9.0
    deck = cyl(68.0, zd0, zd1) - cyl(15.0, zd0 - 1, zd1 + 1)
    for k in range(6):
        deck -= cyl(15.0, zd0 - 1, zd1 + 1, 48, (42 * math.cos(math.radians(60 * k + 30)), 42 * math.sin(math.radians(60 * k + 30))))
    for k in range(4):
        deck += radial_bar(45 + 90 * k, 60.0, 147.0, 16.0, zd0, zd1)
    sv_ = SERVO["dims"]
    deck -= rotz(box(YC[0] - sv_[1] / 2 - 0.3, YC[0] + sv_[1] / 2 + 0.3, -sv_[0] + 10.0 - 0.3, 10.3, zd0 - 1, zd1 + 1), STAGE_AZ)   # servo Y' hangs through here
    parts.append(Part("deck", "F", "Al", deck, prov="[CAD] 2 mm 6061 disc r 68 with 6 lightening holes and 4 diagonal outriggers", note="carries the mast, ESCs, steering stage and the upper shell"))
    # ESCs under the deck on two diagonals (az 315 and 45), outside the pockets
    for nm, az in (("A", -45.0), ("B", 45.0)):
        esc = rotz(box(36.0, 76.0, -17.0, 17.0, -12.0, 0.0), az)
        parts.append(Part(f"esc_{nm}", "F", "FR4", esc, mass_g=35.0, bought=True, prov="[flight params.py] 35 g each, 40 A class [assumed there]", note="motor drive board, 8S"))
    # ---- steering stage: slides along the deck diagonals (az 45 = X', az 135 = Y'), servos on the outriggers
    parts += stage_parts(zd1)
    # ---- avionics stack hung from the upper shell by three CFRP ribs (no posts through the pack sweep)
    zA0 = 84.0
    labels = [("flight_controller", 12.0, "[assumed] FC + IMU + barometer, 12 g"), ("radio_compute", 25.0, "[assumed] radio + camera compute board, 25 g"), ("power_board", 45.0, "[assumed] buck 33.6 V to 12 V / 5 V, fuse, current sense, 45 g")]
    for k, (nm, m, pv) in enumerate(labels):
        parts.append(Part(nm, "F", "FR4", box(-25, 25, -25, 25, zA0 + 11.0 * k, zA0 + 11.0 * k + 8.0), mass_g=m, bought=True, prov=pv, note="avionics board"))
    for k in range(3):
        az = 30 + 120 * k
        zr_ = zA0 + 11.0
        rho_sh = math.sqrt((R - WALL - 0.5) ** 2 - (zr_ + 3.0) ** 2)
        parts.append(Part(f"av_rib_{k}", "F", "CFRP", radial_bar(az, 24.0, rho_sh, 6.0, zr_, zr_ + 3.0), prov="[assumed] 6x3 CFRP rib from the stack to the upper shell wall", note="avionics mount", shellwall=False))
    parts.append(Part("eye_camera", "F", "FR4", box(112.0, 122.0, -9.0, 9.0, 24.0, 42.0), mass_g=10.0, bought=True, prov="[assumed] 18x18x10 camera module behind the eye lens, above pocket phi 100 deg", note="camera"))
    parts.append(Part("camera_bracket", "F", "PETG", box(100.0, 112.0, -9.0, 9.0, 36.0, 42.0), prov="[assumed]", note="camera bracket to the upper shell"))
    # ---- trim: two brass slugs on M5 screws, on the two free diagonals (stage +x' and -y'), +-20 mm radial
    for k, (xs_, ys_) in enumerate(((110.0, 0.0), (0.0, -125.0))):
        a_ = math.radians(BD_STAGE_AZ)
        c = (xs_ * math.cos(a_) - ys_ * math.sin(a_), xs_ * math.sin(a_) + ys_ * math.cos(a_))
        parts.append(Part(f"trim_slug_{k}", "F", "brass", cyl(5.0, 9.0, 19.0, 32, c), mass_g=None, prov="[assumed] 10 mm brass slug on an M5 screw, +-20 mm along the diagonal", note="fine CG trim"))
    # ---- lumped masses that are not drawn (positions stated)
    L = []
    L.append(("harness_and_connectors", "F", 70.0, (0, 0, 20.0), "[assumed] wires, XT90, balance lead, phase leads, fasteners not drawn"))
    L.append(("fasteners_fixed", "F", 25.0, (0, 0, 10.0), "[assumed] screws, standoffs"))
    L.append(("fasteners_A", "A", 22.0, (0, 0, -90.0), "[assumed]"))
    L.append(("fasteners_B", "B", 22.0, (0, 0, -35.0), "[assumed]"))
    L.append(("ribs_and_pads_A", "A", 40.0, (0, 0, -100.0), "[assumed] slot-side ribs, mounting pads not drawn"))
    L.append(("ribs_and_pads_B", "B", 40.0, (0, 0, -35.0), "[assumed]"))
    L.append(("ribs_and_pads_F", "F", 40.0, (0, 0, 40.0), "[assumed]"))
    L.append(("pack_lock_and_cranks", "F", 22.0, (0, 0, 20.0), "[assumed] pack centring lock, 2 cranks, 2 rods"))
    for n, o, m, p, pv in L:
        parts.append(Part(n, o, None, None, mass_g=m, point=p, prov=pv, note="lumped, not drawn"))
    parts += balance(parts)
    return parts, sh


def balance(parts):
    """Fixed brass counterweights on the diagonals (pocket-free) that bring the static CG of the whole vehicle (slide at
    zero, arms as placeholders) onto the mast axis.  The eye, the camera and the servos sit off axis.  Returns Part list."""
    from scipy.optimize import linprog
    M = 0.0; Sx = 0.0; Sy = 0.0
    for p in parts:
        m, c, _, _ = p.props(); M += m; Sx += m * c[0]; Sy += m * c[1]
    for n, o, m, c in lumped_arms("propeller"):
        M += m; Sx += m * c[0]; Sy += m * c[1]
    ca_, sa_ = math.cos(math.radians(STAGE_AZ)), math.sin(math.radians(STAGE_AZ))
    # two candidate bosses on the stage -y' diagonal (az 315 world), 30 mm either side of the diagonal; the other diagonals carry the servos
    pos = [(xs_ * ca_ - ys_ * sa_, xs_ * sa_ + ys_ * ca_) for xs_, ys_ in ((-100.0, 0.0), (0.0, -100.0))]
    # unknown masses m1..m4 >= 0: sum m_i x_i = -Sx, sum m_i y_i = -Sy, minimise the total
    res = linprog([1] * len(pos), A_eq=[[p[0] for p in pos], [p[1] for p in pos]], b_eq=[-Sx, -Sy], bounds=[(0, None)] * len(pos))
    out = []
    for k, (x, y) in enumerate(pos):
        m = float(res.x[k])
        if m < 0.05: continue
        h = m / (RHO["brass"] * math.pi * 8.0 ** 2 * 1e-3)
        out.append(Part(f"balance_weight_{k}", "F", "brass", cyl(8.0, 9.0, 9.0 + h, 48, (x, y)), prov="[calc] sized so the static CG is on the axis; brass 8.5 [task]", note="fixed counterweight in a tapped deck boss"))
    return out


def lumped_arms(mode="propeller"):
    """Arm placeholders (the arm engineer works in parallel): per arm, blade segments at the rotor plane and the
    root part in the slot.  [flight params.py: SEGS_A, SEGS_B, ARM_A_G 430, ARM_B_G 350; 20 g per segment plus servos, a placeholder]"""
    SEGS_A = [0.075] + [0.040] * 6 + [0.020]; SEGS_B = [0.040] * 5 + [0.020]
    out = []
    for k in range(4):
        grp = "A" if k % 2 == 0 else "B"
        az = 90 * k
        segs, r0, zp = (SEGS_A, 121.4, -78.0) if grp == "A" else (SEGS_B, 146.7, -21.0)
        Lc = 31.4
        for i, m in enumerate(segs):
            if mode == "propeller":
                r = r0 + Lc * (i + 0.5); z = zp
            else:
                Pa = C.arm_p(C.P, 0 if grp == "A" else 1)
                nfix = Pa["prop_n_fixed"]; ph = C.joint_phis(Pa)[nfix + i] + 6.0
                tt = C.thickness(Pa, ph); rr = R - tt / 2
                r = rr * math.sin(math.radians(ph)); z = -rr * math.cos(math.radians(ph))
            out.append((f"arm{k}_blade{i}", grp, m * 1e3, (r * math.cos(math.radians(az)), r * math.sin(math.radians(az)), z)))
        root = (430.0 - sum(SEGS_A) * 1e3) if grp == "A" else (350.0 - sum(SEGS_B) * 1e3)
        rr, zr_ = (100.0, -125.0) if grp == "A" else (140.0, -58.0)
        out.append((f"arm{k}_root_in_slot", grp, root, (rr * math.cos(math.radians(az)), rr * math.sin(math.radians(az)), zr_)))
    return out


def export(parts, outdir):
    os.makedirs(outdir, exist_ok=True)
    for f in os.listdir(outdir):
        if f.endswith(".stl"): os.remove(os.path.join(outdir, f))
    for p in parts:
        if p.solid is not None:
            to_trimesh(p.solid).export(os.path.join(outdir, p.fn + ".stl"))


def table(parts):
    rows = []
    for p in parts:
        m, com, I, V = p.props()
        rows.append(dict(name=p.name, owner=p.owner, material=p.mat or "lumped", mass_g=round(m, 2), vol_cm3=round(V / 1e3, 3),
                         com_mm=[round(float(x), 2) for x in com], bought=p.bought, drawn=p.solid is not None, provenance=p.prov, note=p.note))
    return rows


if __name__ == "__main__":
    parts, sh = build()
    export(parts, os.path.join(HERE, "stl"))
    rows = table(parts)
    os.makedirs(os.path.join(HERE, "out"), exist_ok=True)
    with open(os.path.join(HERE, "out", "parts_list.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader()
        for r in rows: w.writerow({**r, "com_mm": " ".join(map(str, r["com_mm"]))})
    json.dump(rows, open(os.path.join(HERE, "out", "parts_table.json"), "w"), indent=1)
    tot = {}
    for r in rows: tot[r["owner"]] = tot.get(r["owner"], 0) + r["mass_g"]
    print({k: round(v, 1) for k, v in tot.items()}, "drawn+lumped total g:", round(sum(tot.values()), 1))
    print(len(parts), "parts")
