"""Hands for the Cephalo-1 modular hand connector, and the tip-bay pad (single source of truth for these parts).
Frame: the connector frame of handmount.py (mm): z = 0 socket mouth, the hand base underside is at ZB = -9.7,
+x toward the arm tip, hands hang toward -z. Every hand starts with the same 5 mm hand plate bolted to the base
(4 x M3 x 8 countersunk into the base inserts) with a wire channel from the centre bore to the -y edge.

  tip_pad()                printed saddle for the tip bay / a 32 mm tube: flat face with 4 M3 inserts for the socket
  fiddlehead()             carrier for the fiddlehead tentacle with its STS3215 winch inside the hand
  picker()                 magnetic screw picker: N52 magnet on a plunger, pulled back by a micro servo to drop the screw
  suction()                suction hand: 4.5 V vacuum pump, 10 mm cup
Each hand function returns {name: (solid, kind)}; kind 'print' = printed part, 'hw' = bought part envelope.
"""
import os
import numpy as np
import manifold3d as mf
import handmount as H

P = H.P
ZB = P["flange_bot"]
PT = 5.0                       # hand plate thickness
ZP = ZB - PT                   # underside of the hand plate
RHO = P["rho"]


def box(x0, x1, y0, y1, z0, z1):
    return mf.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def cylz(x, y, r, z0, z1, n=64):
    return mf.Manifold.cylinder(z1 - z0, r, r, n).translate([x, y, z0])


def cyly(x, z, r, y0, y1, n=64):
    return mf.Manifold.cylinder(y1 - y0, r, r, n).rotate([-90, 0, 0]).translate([x, y0, z])


def cylx(y, z, r, x0, x1, n=64):
    return mf.Manifold.cylinder(x1 - x0, r, r, n).rotate([0, 90, 0]).translate([x0, y, z])


def hand_plate(extra=None):
    """Disc under the hand base (+ optional extension boxes), countersunk M3 holes, wire channel to the -y edge."""
    m = H.cyl(P["R_ring"], ZP, ZB)
    for b in extra or []:
        m += box(b[0], b[1], b[2], b[3], ZP, ZB)
    for k in range(4):
        a = np.radians(45 + 90 * k)
        x, y = P["insert_r"] * np.cos(a), P["insert_r"] * np.sin(a)
        m -= cylz(x, y, 1.7, ZP - 1, ZB + 1, 24)
        m -= mf.Manifold.cylinder(1.5, 3.2, 1.7, 32).translate([x, y, ZP - 0.01])           # countersink (ISO 10642 head 6.0 x 1.65)
    m -= box(-2.5, 2.5, -60, 0, ZB - 3.0, ZB + 1) + cylz(0, 0, 4.5, ZB - 3.0, ZB + 1)       # wire channel in the top face
    return m


def base_screws():
    out = []
    for k in range(4):
        a = np.radians(45 + 90 * k)
        x, y = P["insert_r"] * np.cos(a), P["insert_r"] * np.sin(a)
        out.append(mf.Manifold.cylinder(1.5, 3.0, 1.5, 24).translate([x, y, ZP]) + cylz(x, y, 1.5, ZP + 1.4, ZP + 8.0, 16))
    return out


# ---------------------------------------------------------------- tip-bay pad
TP = dict(len=70.0, wid=32.0, t0=3.0, h=8.0, R=16.0, wire_r=9.6, band_x=29.0, band_w=9.0, band_d=1.0)


def tip_pad():
    """Flat face down onto the socket (z = z_top), cradle up for the dia 32 tip bay. Until the tip-bay shell exists it
    clamps onto any 32 mm tube with two hose clamps or zip ties in the end grooves."""
    z0 = P["z_top"]
    c = 5.0
    L, W = TP["len"], TP["wid"]
    rr = mf.CrossSection([[(-L / 2 + c, -W / 2 + c), (L / 2 - c, -W / 2 + c), (L / 2 - c, W / 2 - c), (-L / 2 + c, W / 2 - c)]]).offset(c, mf.JoinType.Round, 2.0, 64)
    m = mf.Manifold.extrude(rr, TP["h"]).translate([0, 0, z0])
    m -= cylx(0, z0 + TP["t0"] + TP["R"], TP["R"], -L, L, 180)
    m -= cylz(0, 0, TP["wire_r"], z0 - 1, z0 + 20)
    sx, sy = P["screw_xy"]
    for x in (-sx, sx):
        for y in (-sy, sy):
            m -= cylz(x, y, 2.0, z0 - 1, z0 + 5.0, 32)                                       # M3 heat-set insert, hole 4.0 x 5.0
    for s in (-1, 1):
        m -= box(s * TP["band_x"] - TP["band_w"] / 2, s * TP["band_x"] + TP["band_w"] / 2, -W, W, z0 - 1, z0 + TP["band_d"])
    return m


# ---------------------------------------------------------------- fiddlehead hand
FH = dict(xs=-16.0, servo=(45.2, 35.0, 24.7), shaft_from_end=11.4, spool_r=8.0, flange_r=11.0, root=(22.0, 28.0, 17.0), chan=16.0,
          wall=4.6, cheek=3.0, n_seg=20, taper=0.926)


def fiddlehead():
    xs = FH["xs"]; Ls, Hs, Ws = FH["servo"]
    zs = ZP - 0.3 - Ws / 2                                   # shaft axis height
    x0, x1 = xs - FH["shaft_from_end"], xs - FH["shaft_from_end"] + Ls
    yf = -5.5; yb = yf - Hs                                  # servo output face, back face
    w = FH["wall"]; zw = zs - Ws / 2 - 0.3                   # bottom of the walls
    xr = x0 - w - 0.3                                        # front of the tentacle root (behind the -x wall)
    lr, dr, hr = FH["root"]
    zt = zs - FH["spool_r"] + FH["chan"]                     # top (backbone side) of the tentacle
    servo = box(x0, x1, yb, yf, zs - Ws / 2, zs + Ws / 2)
    horn = cyly(xs, zs, 10.0, yf, yf + 1.5)
    spool = cyly(xs, zs, FH["spool_r"], -3.5, 3.5) + cyly(xs, zs, FH["flange_r"], -4.0, -3.5) + cyly(xs, zs, FH["flange_r"], 3.5, 4.0)
    plate = hand_plate([(x0 - w - 0.2, x1 + w + 0.2, yb - 2.5, yf + 2.0), (xr - lr - 0.5, x0 - w - 0.2, -dr / 2 - 0.3 - FH["cheek"], dr / 2 + 0.3 + FH["cheek"])])
    car = plate
    car += box(x0 - w - 0.2, x1 + w + 0.2, yb - 2.5, yb - 0.2, zw, ZP + 0.5)                 # back wall
    car += box(x0 - w - 0.2, x0 - 0.2, yb - 2.5, yf, zw, ZP + 0.5)                           # -x end wall
    car += box(x1 + 0.2, x1 + w + 0.2, yb - 2.5, yf + 2.0, zw, ZP + 0.5)                     # +x end wall
    car += box(x1 - 2.8, x1 + w + 0.2, yf + 0.2, yf + 2.0, zw, ZP + 0.5)                     # +x front lip
    car += box(xs + FH["flange_r"] + 1.5, x1 - 2.8, yf + 0.2, yf + 2.0, ZP - 3.0, ZP + 0.5)   # plate lip in front of the servo face
    for s in (-1, 1):                                                                        # fork cheeks for the tentacle root
        y0 = s * (dr / 2 + 0.3); y1 = s * (dr / 2 + 0.3 + FH["cheek"])
        ch = box(xr - lr - 0.5, xr + 0.0, min(y0, y1), max(y0, y1), zt - hr - 1.5, ZP + 0.5)
        car += ch
    bolts = []
    for fx in (0.3, 0.7):
        xb = xr - lr * fx; zb = zt - hr / 2
        car -= cyly(xb, zb, 1.7, -40, 40, 24)
        bolts.append(cyly(xb, zb, 1.5, -dr / 2 - 6.5, dr / 2 + 6.5, 16))
    for xc in (x0 - w / 2 - 0.2, x1 + w / 2 + 0.2):                                          # cap inserts in the end walls
        car -= cylz(xc, (yb + yf) / 2, 2.0, zw - 1, zw + 5.0, 32)
    cap = box(x0 - w - 0.2, x1 + w + 0.2, yb - 2.5, yf + 2.0, zw - 2.2, zw - 0.0)
    cap += box(xs + FH["flange_r"] + 1.5, x1 - 3.0, yf + 0.2, yf + 2.0, zw - 0.1, zw + 2.5)
    for xc in (x0 - w / 2 - 0.2, x1 + w / 2 + 0.2):
        cap -= cylz(xc, (yb + yf) / 2, 1.7, zw - 5, zw + 1, 24)
    root = box(xr - lr, xr, -dr / 2, dr / 2, zt - hr, zt)
    segs = []; x = xr - lr; l, d, h = lr, dr, hr
    for k in range(1, FH["n_seg"]):
        l, d, h = l * FH["taper"], d * FH["taper"], h * FH["taper"]
        segs.append(box(x - l + 0.4, x, -d / 2, d / 2, zt - h, zt)); x -= l
    cable = cylx(0.0, zt - FH["chan"], 0.5, x, xs, 12)
    out = {"carrier": (car, "print"), "servo_cap": (cap, "print"), "STS3215": (servo, "hw"), "horn": (horn, "hw"), "spool": (spool, "print"),
           "tentacle_root": (root, "hw"), "tentacle": (mf.Manifold.compose(segs), "hw"), "cable": (cable, "hw"),
           "root_bolts": (mf.Manifold.compose(bolts), "hw")}
    out["_info"] = dict(shaft=(xs, zs), tentacle_top_z=zt, root_front_x=xr, handle_xz=(xr - 25.0, zt - hr - 16.0), lowest_z=zw - 2.2)
    return out


# ---------------------------------------------------------------- magnetic screw picker
PK = dict(xh=-10.0, servo=(23.0, 29.0, 11.8), shaft_from_end=6.0, horn_r=10.0, stroke=8.0, nose_len=35.0, nose_r=4.0, bore_r=2.2,
          magnet=(4.0, 10.0), ny=2.75)


def picker(retract=0.0):
    xh = PK["xh"]; Ls, Hs, Ws = PK["servo"]
    zh = ZP - 1.8 - Ws / 2
    x0, x1 = xh - PK["shaft_from_end"], xh - PK["shaft_from_end"] + Ls
    y1 = -1.0; y0 = y1 - (Hs - 3.0)                           # body; the output boss reaches y = +2
    ny = PK["ny"]
    servo = box(x0, x1, y0, y1, zh - Ws / 2, zh + Ws / 2) + box(x0 - 4.7, x1 + 4.7, -12.2, -9.7, zh - Ws / 2, zh + Ws / 2) + cyly(xh, zh, 2.4, y1, 2.0)
    ang = np.degrees(np.arcsin((PK["stroke"] / 2 - retract) / PK["horn_r"]))                 # horn angle: tip down = magnet out
    horn = box(-2.0, PK["horn_r"] + 1.5, 0, 1.5, -2.0, 2.0).rotate([0, ang, 0]).translate([xh, 2.0, zh])
    tip = np.array([xh + PK["horn_r"] * np.cos(np.radians(ang)), ny, zh - PK["horn_r"] * np.sin(np.radians(ang))])
    body = hand_plate([(x0 - 5.5, x1 + 5.5, y0 - 0.5, 0.0)])
    for xa, xb in ((x0 - 5.5, x0 - 0.2), (x1 + 0.2, x1 + 5.5)):                               # ear posts
        body += box(xa, xb, -9.5, -4.0, zh - Ws / 2 - 0.7, ZP + 0.5)
    for xe in (x0 - 2.35, x1 + 2.35):
        body -= cyly(xe, zh, 0.8, -10, -3.5, 16)                                             # pilot for the servo's own screws
    zn = zh - PK["horn_r"] - 2.5                                                              # top of the nose block
    nose_tip = zn - 5.0 - PK["nose_len"]
    body += box(-4.5, 4.5, ny - 4.3, ny + 5.3, zn - 5.0, zn)                                  # nose block
    body += box(-4.5, 4.5, ny + 2.3, ny + 5.3, zn - 0.5, ZP + 0.5)                            # leg up to the plate
    body += cylz(0, ny, PK["nose_r"], nose_tip, zn - 4.5)
    body -= cylz(0, ny, PK["bore_r"], nose_tip - 1, zn + 1, 32)
    md, ml = PK["magnet"]
    zm = nose_tip + retract
    magnet = cylz(0, ny, md / 2, zm, zm + ml, 32)
    plunger = cylz(0, ny, 2.05, zm + ml - 2.0, zm + ml + 14.0, 32) - cylz(0, ny, md / 2 + 0.05, zm + ml - 3.0, zm + ml, 32)
    top = np.array([0.0, ny, zm + ml + 13.0])
    rod = mf.Manifold.hull(mf.Manifold.sphere(0.5, 12).translate(tip.tolist()) + mf.Manifold.sphere(0.5, 12).translate(top.tolist()))
    buck = box(x0 + 2.0, x0 + 20.0, y0 + 4.0, y0 + 14.0, zh - Ws / 2 - 5.2, zh - Ws / 2 - 0.2)
    out = {"picker_body": (body, "print"), "plunger": (plunger, "print"), "SG92R": (servo, "hw"), "horn": (horn, "hw"), "magnet": (magnet, "hw"),
           "pushrod": (rod, "hw"), "buck_5V": (buck, "hw")}
    out["_info"] = dict(nose_tip_z=nose_tip, shaft=(xh, zh), rod_len=float(np.linalg.norm(tip - top)), horn_deg=float(ang), lowest_z=nose_tip)
    return out


# ---------------------------------------------------------------- suction hand
SU = dict(pump=(27.0, 62.0), py=-7.0, stem_xy=(0.0, 13.0), stem_r=5.5, stem_bore=1.5, stem_len=46.0, cup=(10.0, 9.0))


def suction():
    dp, lp = SU["pump"]; py = SU["py"]
    zp = ZP - 0.5 - dp / 2
    pump = cylx(py, zp, dp / 2, -lp / 2, lp / 2) + cyly(lp / 2 - 9.0, zp, 2.15, py + dp / 2 - 1, py + dp / 2 + 6.0, 16)   # side inlet nipple
    body = hand_plate([(-lp / 2, lp / 2, py - dp / 2 - 20.0, 0.0), (-6.0, 6.0, 0.0, 19.0)])
    for xa, xb in ((-24.0, -17.0), (8.0, 15.0)):                                             # two cradle blocks, zip tie around each
        body += box(xa, xb, py - dp / 2 - 2.0, py + dp / 2 + 2.0, zp - 2.0, ZP + 0.5)
    body -= cylx(py, zp, dp / 2 + 0.25, -lp, lp)
    for xa in (-20.5, 11.5):
        body -= box(xa - 2.2, xa + 2.2, py - dp / 2 - 1.0, py - dp / 2 + 0.6, zp - 5, ZP + 0.6) + box(xa - 2.2, xa + 2.2, py + dp / 2 - 0.6, py + dp / 2 + 1.0, zp - 5, ZP + 0.6)
    sx, sy = SU["stem_xy"]; zs = ZP - SU["stem_len"]
    body += cylz(sx, sy, SU["stem_r"], zs, ZP + 0.5)
    body += cylx(sy, ZP - 9.0, 2.15, sx - SU["stem_r"] - 7.0, sx)                             # tube nipple toward -x
    body -= cylz(sx, sy, SU["stem_bore"], zs - 1, ZP - 9.0, 24) + cylx(sy, ZP - 9.0, 1.0, sx - SU["stem_r"] - 8.0, sx, 16)
    body -= cylz(sx, sy, 3.2, zs - 1, zs + 7.0, 32)                                            # M5 heat-set insert, hole 6.4 x 7
    dc, hc = SU["cup"]
    cup = mf.Manifold.cylinder(hc, dc / 2, 3.0, 32).translate([sx, sy, zs - hc]) + cylz(sx, sy, 2.4, zs - 0.01, zs + 5.0, 16)
    fet = box(-27.0, -1.6, py - dp / 2 - 19.9, py - dp / 2 - 2.2, ZP - 7.2, ZP)
    buck = box(3.0, 21.0, py - dp / 2 - 12.5, py - dp / 2 - 2.5, ZP - 5.0, ZP)
    out = {"suction_body": (body, "print"), "pump_ZR370": (pump, "hw"), "cup_10mm": (cup, "hw"), "mosfet_driver": (fet, "hw"), "buck_5V": (buck, "hw")}
    out["_info"] = dict(cup_z=zs - hc, pump_axis_z=zp, lowest_z=min(zs - hc, zp - dp / 2 - 2))
    return out


HANDS = {"fiddlehead": fiddlehead, "picker": picker, "suction": suction}
HW_MASS = {"fiddlehead": {"STS3215": 55.0, "tentacle (est.)": 35.0, "bolts, cable, horn (est.)": 6.0},
           "picker": {"SG92R": 9.0, "magnet 4x10 N52": 0.9, "buck #4739 (est.)": 2.0, "wire, screws (est.)": 2.0},
           "suction": {"pump #4699 (est.)": 50.0, "MOSFET driver #5648 (est.)": 3.0, "buck #4739 (est.)": 2.0, "cup, tube, insert (est.)": 4.0}}


def export_stls(d="hands_stl"):
    os.makedirs(d, exist_ok=True)
    H.to_trimesh(tip_pad().translate([0, 0, -P["z_top"]])).export(f"{d}/tip_pad.stl")
    for hn, fn in HANDS.items():
        for n, v in fn().items():
            if n != "_info" and v[1] == "print":
                m = v[0]
                if n in ("carrier", "picker_body", "suction_body"):
                    m = m.rotate([180, 0, 0]).translate([0, 0, ZB])            # print: plate top face on the bed
                elif n == "servo_cap":
                    m = m.translate([0, 0, -m.bounding_box()[2]])
                elif n == "spool":
                    m = m.rotate([90, 0, 0]); m = m.translate([0, 0, -m.bounding_box()[2]])
                else:
                    m = m.translate([0, 0, -m.bounding_box()[2]])
                H.to_trimesh(m).export(f"{d}/{hn}_{n}.stl")


if __name__ == "__main__":
    tp = tip_pad()
    print("tip_pad", tp.status(), len(tp.decompose()), round(tp.volume() / 1000 * RHO, 1), "g")
    for hn, fn in HANDS.items():
        parts = fn()
        for n, v in parts.items():
            if n == "_info":
                print("  info", {k: (np.round(x, 2).tolist() if not isinstance(x, float) else round(x, 2)) for k, x in v.items()})
            else:
                print(f"{hn:11s} {n:14s} {v[1]:5s} status {v[0].status()} bodies {len(v[0].decompose())} vol {v[0].volume() / 1000:.2f} cm3")
    export_stls()
