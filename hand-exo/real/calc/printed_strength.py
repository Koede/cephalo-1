"""R3a calc 4: three highest-stress printed parts, with a layer-adhesion knock-down. mm, N, MPa.
PETG strengths (looked up: bom_verified.md S19, Polymaker PolyLite PETG TDS V5.2 vs V5.4,
https://polymaker.com/wp-content/uploads/lana-downloads/PolyLite_PETG_TDS_EN_V5.4.pdf, read through a search summary, not opened):
  V5.2 XY 31.9, Z 13.4 (ratio 0.42);  V5.4 XY 50.8, Z 42.8 (ratio 0.84).  Sheets disagree -> design on the V5.2 pair.
A second look-up (search summary of a Weibull study on PETG, https://espace2.etsmtl.ca/32374/1/83%20-%20Weibull%20analysis%20of%20the%20effect%20of%20d.pdf): X 47, Y 50, Z 30 MPa (ratio about 0.6).
"""
import numpy as np
XY, Z = 31.9, 13.4
nu = 0.35   # (guess)
print(f"allowable (ultimate, worst sheet): in-layer {XY} MPa, across layers {Z} MPa; target SF >= 3 at working load, >= 2 at overload (guess criteria)\n")

# ---- 1. cup end wall: simply supported rectangular plate 16.6 x 15.6 (inner opening), central circular load patch of the pad (165 mm2)
a, b = 16.6, 15.6
r0 = np.sqrt(165 / np.pi)
print("1. cup end wall (plate, normal along x). Tension on the rear face acts along y and z; z is across layers if the splint is printed with z up.")
for t in (3.0, 4.0):
    for F in (30.0, 90.0):
        s = 3 * F / (2 * np.pi * t**2) * ((1 + nu) * np.log(2 * b / (np.pi * r0)) + 1.0)   # Roark-type central load, simply supported (recalled formula, guess)
        print(f"   t={t}: F={F:4.0f} N  sigma={s:5.2f} MPa   SF across layers {Z/s:4.1f}  in layer {XY/s:5.1f}")

# ---- 2. pawl tooth: PETG tooth vs steel dowel, and the notch in the shuttle
print("\n2. pawl tooth and shuttle notch (push 30 N working, 90 N overload; tooth 2.4 high, 3.0 wide, contact on the notch rear face)")
for F in (30.0, 90.0):
    M = F * 2.4 / 2
    Zs = 3.0 * 3.0**2 / 6                        # PETG tooth 3.0 wide x 3.0 deep
    sp = M / Zs
    print(f"   F={F:4.0f}: PETG tooth bending {sp:5.1f} MPa -> SF {XY/sp:4.1f} (in layer);  steel dowel D2.0 x 3.0 long: notch bearing {F/(2.0*3.0):5.1f} MPa -> SF vs XY {XY/(F/6.0):4.1f}; vs Z {Z/(F/6.0):4.1f}")
    A_back = (10.0 - 2.4) * 3.5                   # S section behind the notch in tension along x
    print(f"      shuttle section behind notch {A_back:.1f} mm2: tension {F/A_back:4.1f} MPa -> SF {XY/(F/A_back):4.1f}")
    print(f"      shear-out of the notch lip, 4.0 long x 3.5 wide: {F/(4.0*3.5):4.1f} MPa (shear allowable 0.6 x XY = {0.6*XY:.0f})")

# ---- 3. boss web: bearing reaction at stall torque, eccentric to the web mid plane
print("\n3. hinge boss web (y 20.6..23.0, x -24..0, z -13..18.5). Load path z, across layers if the plate is printed flat.")
for lab, RA in (("1.1 A", 24.5), ("stall", 36.6)):
    for tw in (2.4, 3.6):
        A = 24.0 * tw
        e = 21.8 - 19.25
        M = RA * e
        Zs = 24.0 * tw**2 / 6
        s = RA / A + M / Zs
        print(f"   {lab}: R_A={RA:4.1f} N web {tw} mm: sigma={s:4.2f} MPa  SF across layers {Z/s:4.1f}")
print("   bearing bore for MR63ZZ: press-fit hoop stress for 0.10 mm interference on D6 (E 2000 MPa guess, thick wall):",
      round(2000 * 0.10 / 6 / 2, 0), "MPa (a mean hoop value, with creep in PETG): the spec uses a SLIP bore D6.05 + retaining compound instead")
# ---- inserts / screws
print("\n4. heat-set insert pull-out and the arm slider (for reference)")
Ft = 24.5 * 1.43   # worst slider-screw force: F1 = F*x2/(x2-x1) with x1=20, x2=34
print(f"   slider screw lateral force {Ft:.0f} N (F 10 N, screws 14 mm apart, couple makes 2.4 F and 1.4 F): M2.5 shank in a PETG slot wall 3.8 x 2.7: bearing {35/(2.5*3.8):.1f} MPa")
