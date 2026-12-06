"""Take-off and landing numbers: blade against floor, ground effect on lift-off speed, spool-up time and energy, start-up torque
reaction on the body, blade droop and centrifugal stiffness at low speed, slope limit.  python3 takeoff_calc.py  (about 30 s)
Writes takeoff_calc_out.txt."""
import sys, os, json, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import aero, rigid, params as PR
G = 9.81
out = []
def P(s=""): out.append(s); print(s)
V = rigid.Vehicle()
M = json.load(open(os.path.join(HERE, "..", "..", "cephalo3", "cephalo3_mockup.json")))
P("BLADE AGAINST FLOOR (ball resting on its bottom pole, centre 150 mm above the floor) [CAD mockup json]")
for r in M["rotors"]:
    zlo, zhi = r["blade_z_range_mm"]
    t_root, t_tip = 22.6 if r["group"] == "A" else 21.0, 13.0
    P(f"  rotor {r['group']}: blade centre line z {zlo:.0f} to {zhi:.0f} mm from the ball centre -> {150+zlo:.0f} to {150+zhi:.0f} mm above the floor; with the lens half-thickness (root {t_root/2:.0f} mm, tip {t_tip/2:.1f} mm) the lowest surface is {150+zlo-t_root/2:.0f} mm (root end) above the floor")
P("  The blades clear the floor by 48 mm (rotor A) with the ball upright.  Tilt of the ball by e lowers the downhill tip: tip radius 0.363 m, so clearance is lost at "
  f"{math.degrees(math.asin(0.048/0.363)):.1f} deg of tilt, which is {0.150*math.asin(0.048/0.363)*1e3:.0f} mm of rolling (a ball tilts 1 rad per radius rolled).")
P("  So the ball must not roll while the blades are out: the floor must be level to within the slope at which a free ball starts to roll, and landing speed must be near zero.")
P(f"  Slope at which a ball starts to roll: rolling resistance coefficient 0.005 to 0.02 on a hard floor [assumed] -> {math.degrees(0.005):.2f} to {math.degrees(0.02):.2f} deg.  Level the floor to 0.3 deg or use a shallow cradle (see the note).")
P("  Contact of the turning cap with the floor: the cap's pole is on the axis, so the contact is a point of 0.5 mm radius [Hertz estimate, assumed], friction torque on rotor A = "
  f"mu N a = 0.5 x {V.m*G:.0f} N x 0.0005 m = {0.5*V.m*G*0.0005:.3f} N m, against {V.QA0:.2f} N m aerodynamic torque: negligible (0.5 %).")
P("\nGROUND EFFECT AT LIFT-OFF (aero.py; k = max(1-(R/4z)^2, 0.55), R the mean radius 0.26 m of rotor A, z the plane height above the floor)")
z0 = 0.150 + PR.Z_A
for dz, lab in ((0.0, "on the floor"), (0.05, "belly 50 mm up"), (0.2, "belly 0.2 m"), (0.5, "belly 0.5 m"), (1.0, "belly 1.0 m"), (None, "out of ground effect")):
    zc = None if dz is None else z0 + dz
    zcb = 5.0 if dz is None else (0.150 - V.z_cg + dz)
    o = V.aero(np.zeros(3), np.zeros(3), np.zeros(3), V.OmA0, V.OmB0, z_world=zcb)
    P(f"  {lab:22s}: rotor A plane {('%.2f' % (z0+dz)) if dz is not None else 'far':>5s} m above floor, thrust at hover speed {o['F'][2]:6.1f} N ({o['F'][2]/(V.m*G):.2f} x weight)")
# lift-off speed with and without ground effect
for lab, zcb in (("on the floor (ground effect)", 0.150 - V.z_cg), ("far from the floor", 5.0)):
    lo, hi = 0.3, 1.3
    for _ in range(18):
        mid = 0.5 * (lo + hi)
        o = V.aero(np.zeros(3), np.zeros(3), np.zeros(3), V.OmA0 * mid, V.OmB0 * mid, z_world=zcb)
        if o["F"][2] < V.m * G: lo = mid
        else: hi = mid
    P(f"  speed fraction at which thrust equals weight, {lab}: {0.5*(lo+hi):.3f} of hover speed ({0.5*(lo+hi)*V.OmA0*30/math.pi:.0f} / {0.5*(lo+hi)*V.OmB0*30/math.pi:.0f} rpm)")
P("  (ground effect on an annular disc with a ball in its middle is unmeasured; the floor k_min = 0.55 stands in for it.  With k_min = 0.8 the gain is much smaller.)")
for km in (0.55, 0.8, 1.0):
    V.kmin = km
    o = V.aero(np.zeros(3), np.zeros(3), np.zeros(3), V.OmA0, V.OmB0, z_world=0.150 - V.z_cg)
    P(f"   k_min {km}: thrust on the floor at hover speed {o['F'][2]/(V.m*G):.2f} x weight")
V.kmin = 0.55
P("\nSPOOL-UP (both rotors together, speed ratio held, motor torque limit 3.6 N m, quasi-steady aerodynamic torque)")
IA, IB = V.I_A, V.I_B
KEA, KEB = 0.5 * IA * V.OmA0 ** 2, 0.5 * IB * V.OmB0 ** 2
P(f"  rotor inertia about the mast: A {IA:.4f}, B {IB:.4f} kg m2 [calc from the mass list]; kinetic energy at hover speed: A {KEA:.0f} J, B {KEB:.0f} J, total {KEA+KEB:.0f} J = {(KEA+KEB)/3600:.2f} Wh")
t = 0.0; om = np.zeros(2); dt = 0.01; tl = None; rows = []
Qhov = (V.QA0, V.QB0)
while t < 30:
    f = om[0] / V.OmA0
    Qa = V.QA0 * f ** 2; Qb = V.QB0 * f ** 2        # torque goes with speed squared (profile drag and induced both)
    tq = (min(3.6, Qa + 25.0 * 0.0 + 1.6), min(3.6, Qb + 1.6))      # 1.6 N m of spare torque for acceleration (ratio-matched speed ramp)
    # ratio-matched: A accelerates with torque such that I_A dA = I_B dB * ratio
    aA = (tq[0] - Qa) / IA
    om[0] += aA * dt; om[1] = om[0] * V.OmB0 / V.OmA0
    t += dt
    if f > 1.0: break
P(f"  with a spare torque of 1.6 N m per motor for acceleration the spool to hover speed takes {t:.1f} s (the controller ramps the set-point in 7 s to 88 %).")
P(f"  Start-up torque reaction on the body: the two motors push on the body with tau_B - tau_A.  With the speed ratio held at {V.OmB0/V.OmA0:.3f} and I_B/I_A = {IB/IA:.3f} (ballast makes I_A OmA = I_B OmB) the inertial parts cancel exactly; the aerodynamic parts cancel when Q_A = Q_B.")
P(f"  A mismatch of 5 % in the ratio during the ramp gives a torque of up to {0.05*IA*V.OmA0/7:.3f} N m on the body for 7 s: body yaw inertia {V.I_z-V.I_A-V.I_B:.4f} kg m2 -> {0.05*IA*V.OmA0/7/(V.I_z-V.I_A-V.I_B):.1f} rad/s2.  The yaw loop holds this; the floor friction at the contact point is 0.01 N m.")
P("\nBLADE DROOP AND CENTRIFUGAL STIFFNESS (blade of 8 segments, A)")
segs = [(m, 0.1214 + 0.0314 * (i + 0.5)) for i, m in enumerate(PR.SEGS_A)]
mb = sum(m for m, _ in segs); Ib = sum(m * (r - 0.1214) ** 2 for m, r in segs)
Mg = G * sum(m * (r - 0.1214) for m, r in segs)
P(f"  blade mass {mb*1e3:.0f} g, flap inertia about the exit hinge {Ib:.4f} kg m2, gravity moment about the exit hinge {Mg:.2f} N m [calc from the repo mass list]")
for rpm in (0, 100, 200, 300, 500, 1000):
    om_ = rpm * math.pi / 30
    k = Ib * om_ ** 2 * (1 + 0.1214 * sum(m * (r - 0.1214) for m, r in segs) / max(Ib, 1e-9) / 1.0 * 0)   # restoring moment per radian: Omega^2 I_flap (+ hinge offset term, neglected)
    P(f"  {rpm:5d} rpm: centrifugal flap stiffness {k:7.2f} N m/rad -> droop under gravity {math.degrees(Mg/k) if k>1e-6 else float('inf'):7.2f} deg")
P("  Below about 100 rpm the blade hangs on its exit hinge and the exit servo or lock must hold it; above 300 rpm the centrifugal pull holds it within a degree.")
P("  A blade that is only partly deployed when the rotor spins is pulled to the level position by the centrifugal moment and slams into its stop with the whole 1.4 to 1.6 kN pull: do not spool until every exit hinge reports at its stop.")
open(os.path.join(HERE, "takeoff_calc_out.txt"), "w").write("\n".join(out) + "\n")
