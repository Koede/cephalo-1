"""Mesh clearance of the real teeth and threads (toolhand_r2_cad + toolhand_r2_gears), through full tooth periods (2026-12-11).
The collision sweeps use tip-cylinder envelopes for the worm / wheel and the screw / nut (helical motion); this checks the real geometry:
  * worm vs wheel: worm clocking scan, then the wheel turned through one pitch with the worm turned in step; backlash by turning the wheel until contact
  * spin pinion vs ring: ring turned through one tooth pitch with the pinion in step; backlash
  * feed chain A - I1 - I2 - B turned through one pitch of A
  * screw vs nut at several nut positions (the screw turned with the nut's travel)
Everything must overlap by 0 mm3."""
import os, json, math, sys
import numpy as np
import manifold3d as mf
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import toolhand_r2_cad as C
from toolhand_revolver_cad import cyl
P = C.P; HERE = C.HERE


def ov(a, b):
    return mf.Manifold.batch_boolean([a, b], mf.OpType.Intersect).volume()


def rotz(m, deg, c):
    return m.translate([-c[0], -c[1], 0]).rotate([0, 0, deg]).translate([c[0], c[1], 0])


def roty(m, deg, x, z):
    return m.translate([-x, 0, -z]).rotate([0, deg, 0]).translate([x, 0, z])


res = {}
# ---------------- worm / wheel
cy = C.cylinder(real=True)
wz0, wz1 = C.ZW - P["wheel_t"] / 2, C.ZW + P["wheel_t"] / 2
band = cyl(20.0, wz0 - 0.5, wz1 + 0.5, (C.CX, 0), 96)
wheel = mf.Manifold.batch_boolean([cy, band], mf.OpType.Intersect)                    # the wheel zone of the cylinder only (teeth, slits, sleeve)
best = None; scan = []
for psi in np.arange(0.0, 360.0, 10.0):
    w = roty(C.real_worm(0.0), float(psi), C.XW, C.ZW)
    v = ov(w, wheel); scan.append((float(psi), round(v, 4)))
    if best is None or v < best[1]:
        best = (float(psi), v)
res["worm clocking scan at wheel angle 0 (deg, overlap mm3)"] = scan
psi0 = best[0]
# refine around the minimum
for psi in np.arange(psi0 - 10.0, psi0 + 10.01, 1.0):
    w = roty(C.real_worm(0.0), float(psi), C.XW, C.ZW); v = ov(w, wheel)
    if v < best[1] - 1e-9:
        best = (float(psi), v)
psi0 = best[0]
res["best worm clocking psi0 (deg) and overlap there (mm3)"] = [psi0, round(best[1], 5)]
psi0 = C.WORM_PSI                                                                     # the design clocking (centres the free turn)
tests = {}
for sgn in (+1, -1):
    worst = 0.0; rows = []
    for g in np.arange(0.0, 24.01, 2.0):
        wh = rotz(wheel, float(g), (C.CX, 0))
        w = roty(C.real_worm(0.0), psi0 + sgn * 15.0 * float(g), C.XW, C.ZW)
        v = ov(w, wh); worst = max(worst, v); rows.append(round(v, 4))
    tests[sgn] = (worst, rows)
res["worm in step with the wheel through one pitch (24 deg), worm turn sign +1 / -1: worst overlap (mm3)"] = {str(k): round(v[0], 4) for k, v in tests.items()}
sg = min(tests, key=lambda k: tests[k][0])
res["worm sense that meshes"] = sg
res["worm overlap per 2 deg of wheel turn at that sense (mm3)"] = tests[sg][1]
# backlash: turn the wheel (worm fixed) until contact
bl = {}
w0 = roty(C.real_worm(0.0), psi0, C.XW, C.ZW)
for s_ in (+1, -1):
    d = 0.0
    while d < 6.0:
        d += 0.05
        if ov(w0, rotz(wheel, s_ * d, (C.CX, 0))) > 1e-3:
            break
    bl[s_] = round(d - 0.05, 2)
res["worm-wheel free turn of the wheel before contact, + / - (deg); at the cylinder chamber ring (E %.2f) 1 deg = %.2f mm" % (C.E, C.E * math.pi / 180)] = bl
res["WORM_PSI to set in toolhand_r2_cad (deg)"] = psi0
# ---------------- spin pinion vs ring
sp = C.spindle(); pin = C.pinion(0.0); x0, y0 = C.motor_xy(0.0)
ring_only = mf.Manifold.batch_boolean([sp, cyl(20.0, C.Z_RGEAR[0] - 0.2, C.Z_RGEAR[1] + 0.2)], mf.OpType.Intersect)
pitch = 360.0 / P["ring_z"]; worst = 0.0
for g in np.arange(0.0, pitch + 0.01, pitch / 18.0):
    r = ring_only.rotate([0, 0, float(g)])
    p_ = rotz(pin, -float(g) * P["ring_z"] / P["pin_z"], (x0, y0))
    worst = max(worst, ov(r, p_))
res["spin pinion vs ring through one ring pitch (%.1f deg): worst overlap (mm3)" % pitch] = round(worst, 5)
bl = {}
for s_ in (+1, -1):
    d = 0.0
    while d < 3.0:
        d += 0.02
        if ov(ring_only.rotate([0, 0, s_ * d]), pin) > 1e-6:
            break
    bl[s_] = round(d - 0.02, 2)
res["ring free turn before contact, pinion fixed, + / - (deg); at the pitch radius %.1f mm: backlash (mm)" % (P["ring_z"] * P["g_m"] / 2)] = [bl, [round(math.radians(abs(v)) * P["ring_z"] * P["g_m"] / 2, 2) for v in bl.values()]]
# ---------------- feed chain
gA = C.feed_screw(); gA = mf.Manifold.batch_boolean([gA, cyl(8.0, P["gear_z0"] - 0.1, P["gear_z1"] + 0.1, C.GA)], mf.OpType.Intersect)
gI1, gI2, gB = C.feed_idler(C.GI1), C.feed_idler(C.GI2), C.feed_gearB()
worst = 0.0
for g in np.arange(0.0, 36.01, 3.0):
    a_ = rotz(gA, float(g), C.GA); i1 = rotz(gI1, -float(g), C.GI1); i2 = rotz(gI2, float(g), C.GI2); b_ = rotz(gB, -float(g) * P["gA_z"] / P["gB_z"], C.GB)
    worst = max(worst, ov(a_, i1), ov(i1, i2), ov(i2, b_))
res["feed chain A-I1-I2-B through one pitch of A: worst overlap (mm3)"] = round(worst, 5)
# ---------------- screw vs nut
sc = C.real_screw(); nut = C.real_nut_arm(); rows = []
for zn in (7.8, 20.0, 40.0, 60.0, 80.0):
    th = (360.0 * zn / P["screw_lead"]) % 360.0
    s_ = rotz(sc, th, C.GA)
    n_ = nut.translate([0, 0, zn])
    rows.append((zn, round(ov(s_, n_), 4)))
res["screw vs nut (screw turned with the nut travel), nut push face at z, overlap (mm3)"] = rows
res["all real-geometry mesh checks pass"] = bool(
    res["best worm clocking psi0 (deg) and overlap there (mm3)"][1] < 0.01 and tests[sg][0] < 0.01 and
    res["spin pinion vs ring through one ring pitch (%.1f deg): worst overlap (mm3)" % pitch] < 0.01 and
    res["feed chain A-I1-I2-B through one pitch of A: worst overlap (mm3)"] < 0.01 and all(v < 0.01 for _, v in rows))
json.dump(res, open(os.path.join(HERE, "toolhand_r2_gearcheck.json"), "w"), indent=1)
for k, v in res.items():
    print(k, "=>", v if len(str(v)) < 300 else str(v)[:300])
