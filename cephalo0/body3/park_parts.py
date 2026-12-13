"""Cephalo-0 body3: the new park hardware (solids, world frame, mm).  Two pins, both parallel to the mast axis (z), both bistable (detent in and out: they stay where they are when the power goes), both with a tapered nose
that enters a funnel in a hardened steel bush and then a cylindrical land (no axial force from the torque).

  B park   fixed bracket on the deck underside, pin from below into a bush in the B drum flange (az 90 deg, radius 33 mm); servo on the bracket (fixed body, firmware pins LOCKB_PWM / EN_LOCKB as in design2).
  A seam   two units on rotor B at az 135 and 315 deg: servo and pin on a plate on the band's lower rim, pin down through the seam gap into a lug on the cap rim (rotor A).  It locks A to B.  The servo is a bus servo on
           the B arm bus (rotor B board), no new pin on the rotor MCU.  Parking A = B parked by the B pin, then A locked to B by the seam pin.
Everything here is [assumed] design; the loads, alignment budget and the servo force are in park_design.py and body_calcs.py."""
import math
import numpy as np
import manifold3d as mf
from body_params import *

SEG = 48

def cyl(r, z0, z1, c=(0.0, 0.0), n=SEG):
    return mf.Manifold.cylinder(z1 - z0, r, r, n).translate([c[0], c[1], z0])

def cone(r0, r1, z0, z1, c=(0.0, 0.0), n=SEG):
    """frustum from radius r0 at z0 to r1 at z1"""
    return mf.Manifold.cylinder(z1 - z0, r0, r1, n).translate([c[0], c[1], z0])

def box(x0, x1, y0, y1, z0, z1):
    return mf.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])

def rotz(m, deg):
    return m.rotate([0, 0, deg])

def rot_xyz(m, deg, az):
    """turn about z by az about the origin"""
    return m.rotate([0, 0, az])


def pin_solid(c, z_tip, d=PIN["d"], nose_len=PIN["nose_len"], tip_d=PIN["tip_d"], length=18.0, n=SEG):
    """Tapered-nose pin along z at c = (x, y): cone from the tip diameter to d over nose_len, then the cylindrical land, total length; tip at z_tip (top).  Cross pin not drawn (clevis, see park_spec)."""
    z_cone0 = z_tip - nose_len
    p = cone(d / 2, tip_d / 2, z_cone0, z_tip, c, n) + cyl(d / 2, z_tip - length, z_cone0, c, n)
    return p

def pin_down(c, z_tip, d=PIN["d"], nose_len=PIN["nose_len"], tip_d=PIN["tip_d"], length=18.0, n=SEG):
    """Same pin pointing DOWN: tip at the bottom z_tip, body up to z_tip + length."""
    p = pin_solid((0.0, 0.0), 0.0, d, nose_len, tip_d, length, n).mirror([0, 0, 1])
    return p.translate([c[0], c[1], z_tip])

def bush_solid(c, z0, z1, od, bore, mouth_d, funnel_depth, funnel_at="bottom", n=SEG):
    """Hardened bush: tube od / bore with a 30 deg half-angle funnel (mouth_d) on the entry face."""
    b = cyl(od / 2, z0, z1, c, n) - cyl(bore / 2, z0 - 1, z1 + 1, c, n)
    if funnel_at == "bottom":
        f = cone(mouth_d / 2, bore / 2, z0, z0 + funnel_depth, c, n)
    else:
        f = cone(bore / 2, mouth_d / 2, z1 - funnel_depth, z1, c, n)
    return b - f

def funnel_depth(mouth_d, bore, half_deg=30.0):
    return (mouth_d - bore) / 2 / math.tan(math.radians(half_deg))


def park_B(zf0, zl, engaged=False):
    """B park: list of dict(name, owner, mat, solid, mass_g, prov, note).  zf0, zl = drum flange z range (1.75, 6.5).  Pin axis at (0, 33) (az 90 deg).  The pin is drawn RETRACTED (flight state) unless engaged=True."""
    out = []
    c = (0.0, PARK_B["r_land"])
    bore = PIN["d"] + PIN["hole_clear"]
    fd = funnel_depth(PIN["bush_od"], bore)
    flange = cyl(34.0, zf0, zl) - cyl(24.0, zf0 - 1, zl + 1)
    flange = flange + box(-6.5, 6.5, 30.0, 37.0, zf0, zl)                 # lug to r 37 around the bush seat (servo Y' hangs at r >= 37.65: 0.65 mm clear)
    flange = flange - cyl(PIN["bush_od"] / 2, zf0 - 1, zl + 1, c)
    out.append(dict(name="drum_flange_B", owner="B", mat="Al", solid=flange, prov="[CAD v3] 4.75 mm ring r 24 to 34 on top of the B drum sleeve with a lug to r 37 at az 90 (v2: ring only, radial O4.2 hole); bush seat O8 at (0, 33)", note="park lock B target ring"))
    bush = bush_solid(c, zf0, zl, PIN["bush_od"], bore, PIN["bush_od"], fd, "bottom")
    out.append(dict(name="park_bush_B", owner="B", mat="steel", solid=bush, prov="[assumed] hardened steel bush OD 8 / bore 6.014, 30 deg funnel from the lower face, pressed in the flange (wall 1 mm)", note="park pin seat"))
    stroke = 8.5
    z_tip_eng = zl + 2.0                                   # tip through the deck lightening hole (hole at (0, 42), r 15, is open there)
    z_tip = z_tip_eng if engaged else z_tip_eng - stroke
    out.append(dict(name="park_pin_B", owner="F", mat="steel", solid=pin_solid(c, z_tip, length=18.0), mass_g=None, prov="[assumed] O6 17-4PH H1025 pin, 6 mm tapered nose (15 deg half angle, tip O2.8), land O6 g6, 18 mm; drawn %s (tip z %.1f), stroke %.1f mm" % ("ENGAGED" if engaged else "RETRACTED", z_tip, stroke), note="park pin B, bistable"))
    pl = box(-12.0, 12.0, 29.5, 68.0, -17.5, -15.5)
    wall = box(-12.0, 12.0, 64.0, 68.0, -17.5, 7.0)
    boss = cyl(4.15, -15.5, -4.0, c)
    br = (pl + wall + boss) - cyl(PIN["d"] / 2 + 0.01, -19.0, 0.0, c)
    out.append(dict(name="park_bracket_B", owner="F", mat="Al", solid=br, prov="[assumed] 2 mm 6061 plate with a 11.5 mm guide boss O8.3 and a 4 mm wall to the deck underside (two M2 into the deck)", note="B park pin guide and servo mount"))
    sv = SERVO_PARK["dims"]
    servo = box(-sv[0] / 2, sv[0] / 2, 38.0, 38.0 + sv[2], -15.5, -15.5 + sv[1])
    out.append(dict(name="park_servo_B", owner="F", mat="Al", solid=servo, mass_g=SERVO_PARK["mass_g"], bought=True, prov="[repo servos.py] SCS0009-class 14 g, 23.2 x 12.1 x 25.3, stall 0.23 N m; lying on its side, y 38 to 63.3, shaft along x at y 43", note="B park servo, fixed body (LOCKB_PWM / EN_LOCKB or the bus, see park_spec)"))
    horn = box(11.7, 13.7, 34.0, 43.0, -10.6, -8.6) + box(3.0, 13.7, 32.5, 35.5, -10.6, -8.6)
    out.append(dict(name="park_horn_B", owner="F", mat="steel", solid=horn, mass_g=0.8, prov="[assumed] 10 mm horn, 2 mm thick, and a link to the pin cross pin; mid-stroke pose", note="park horn B"))
    return out


SEAM_R = 121.0
SEAM_Z = dict(lug=(-73.0, -63.0), plate=(-52.0, -50.0), boss=(-50.0, -43.0), tip_ret=-55.0, stroke=18.0, length=26.0)     # world z ranges [assumed]

def seam_unit(az, zs, engaged=False):
    """One seam lock at azimuth az (built at az 0, radial x, tangential y, then turned).  Where it is, and why (probe in out/probe.py, results in the note):  the pocket parts of the two rotors share the
    annulus r 43 to 110 with NO free layer (A reaches z -41 up to r 98, B reaches down to z -88 from r 54), so a part of one rotor cannot cross it.  From r 110 to 134 the layers separate:
    A hardware up to z -57, B hardware down to z -58 (the seam level).  The unit sits there, at az 143 and 323 (8 deg beside the B spokes at 135 and 315, away from the arm sectors).
    A side: a lug block z -73 .. -63 (r 112 to 129.5) with a foot to the cap rim (r 129.5 .. 131.5, z -71 .. -66.4), bush seat O8 at r 121.
    B side: plate z -52 .. -50 on the band skin (bonded pad at r 134 to 137.7), guide boss z -50 .. -43, the servo beside the pin on the plate, on the side away from arm 2 (tangential -y), the pin 26 mm, tip retracted at z -55 (3 mm below the plate; z -56 intrudes 3.2 mm3 into the A-carried pocket envelope), engaged tip -73."""
    out = []
    c = (SEAM_R, 0.0)
    bore = PIN["d"] + PIN["hole_clear"]
    z0, z1 = SEAM_Z["lug"]
    lug = box(112.0, 129.5, -8.0, 8.0, z0, z1) + box(129.0, 131.5, -8.0, 8.0, z0, -66.4)
    lug = (lug ^ mf.Manifold.sphere(SKIN_IN - 0.3, 96)) - cyl(PIN["bush_od"] / 2, z0 - 1, z1 + 1, c)
    out.append(dict(name="seam_lug_A", owner="A", mat="Al", solid=rotz(lug, az), prov="[assumed] 6061 lug block 8 mm thick (z -73 to -63, r 112 to 129.5, +-8) with a foot to the cap rim (r 129 to 131.5, z -73 to -66.4), two M2 and bond; bush seat O8 at r 121", note="seam lock target on rotor A"))
    fd = funnel_depth(PIN["bush_od"], bore)
    bush = bush_solid(c, z0, z1, PIN["bush_od"], bore, PIN["bush_od"], fd, "top")
    out.append(dict(name="seam_bush_A", owner="A", mat="steel", solid=rotz(bush, az), prov="[assumed] hardened steel bush OD 8 / bore 6.014, 30 deg funnel on the upper face (1.7 mm deep), 8 mm long", note="seam pin seat"))
    p0, p1 = SEAM_Z["plate"]; b0, b1 = SEAM_Z["boss"]
    plate = box(113.0, 137.7, -31.0, 4.6, p0, p1) + box(113.0, 137.7, -6.0, 6.0, p0, p1)
    plate = plate ^ mf.Manifold.sphere(SKIN_IN - 0.3, 96)
    boss = cyl(4.15, p1, b1, c)
    br = (plate + boss) - cyl(PIN["d"] / 2 + 0.01, p0 - 1, b1 + 20.0, c)
    out.append(dict(name="seam_bracket_B", owner="B", mat="Al", solid=rotz(br, az), prov="[assumed] 2 mm 6061 plate bonded to the band skin (pad r 134 to 137.7) and screwed (two M2); guide boss O8.3, 9 mm of guide with the plate", note="seam pin guide and servo mount on rotor B"))
    z_tip = SEAM_Z["tip_ret"] - SEAM_Z["stroke"] if engaged else SEAM_Z["tip_ret"]
    out.append(dict(name="seam_pin", owner="B", mat="steel", solid=rotz(pin_down(c, z_tip, length=SEAM_Z["length"]), az), prov="[assumed] O6 17-4PH H1025 tapered-nose pin, 26 mm; drawn %s (tip z %.1f), stroke %.1f mm" % ("ENGAGED" if engaged else "RETRACTED", z_tip, SEAM_Z["stroke"]), note="seam pin, bistable"))
    sv = SERVO_PARK["dims"]
    servo = box(113.0, 113.0 + sv[0], -6.0 - sv[2], -6.0, p1, p1 + sv[1])
    out.append(dict(name="seam_servo", owner="B", mat="Al", solid=rotz(servo, az), mass_g=SERVO_PARK["mass_g"], bought=True, prov="[repo servos.py] SCS0009-class bus servo 14 g on the B arm bus (new ID), lying on the plate beside the pin, shaft tangential at r 116", note="seam lock servo on rotor B"))
    zh = SEAM_Z["tip_ret"] + SEAM_Z["length"] - 3.0
    horn = box(116.0, SEAM_R + 2.5, -5.5, -3.5, zh - 1.0, zh + 1.0) + box(SEAM_R - 2.5, SEAM_R + 2.5, -5.5, 0.0, zh - 1.0, zh + 1.0)   # drawn 8 mm radius: stroke 18 needs an 11 mm horn at 110 deg (open item, calcs section 12)
    out.append(dict(name="seam_horn", owner="B", mat="steel", solid=rotz(horn, az), mass_g=0.8, prov="[assumed] 8 mm horn on the servo shaft (r 116) and a link to the pin cross pin, retracted pose drawn", note="seam horn"))
    return out


def seam_parts(zs, engaged=False):
    out = []
    for i, az in enumerate(SEAM["az_deg"]):
        for p in seam_unit(az, zs, engaged):
            p = dict(p, name=f"{p['name']}_{i}")
            out.append(p)
    return out
