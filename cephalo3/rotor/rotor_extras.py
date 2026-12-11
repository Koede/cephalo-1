"""Judge, second script: details of the recommended architecture on the mockup now on disk."""
import math
G = 9.81
R, phi_x, L = 0.150, 78.0, 2 * 0.150 * math.sin(math.radians(6))
r_root = R * math.sin(math.radians(phi_x))
segs = [(0.036, r_root + L * (i + 0.5)) for i in range(5)] + [(0.069, r_root + L * 5.5)]
# static torque to hold the level blade at rest, at each blade joint (exit joint first)
for j in range(6):
    rj = r_root + j * L
    tq = G * sum(m * (r - rj) for m, r in segs[j:])
    print(f"hold level at rest, blade joint {j} (arm joint {j+4}): {tq:.3f} N m = {tq/0.44*100:.0f} % of STS3032 stall (0.44 N m, repo)")
# heading of the blade in the meridian frame so that it is level after the cant
eps = 90 - phi_x
for d in (16.4, 18.4, 20.5):
    h = math.degrees(math.atan(math.tan(math.radians(eps)) / math.cos(math.radians(d)))) - eps
    print(f"cant {d}: blade heading before the cant {h:+.2f} deg above level; pitch {math.degrees(math.asin(math.sin(math.radians(d))*math.sin(math.radians(phi_x)))):.2f} deg")
# tip thruster: speed, propeller rpm, gyroscopic couple
for m, om_rpm, V, F in ((2.5, 1308, 43.7, 1.94), (2.84, 1395, 46.6, 2.21)):
    Om = om_rpm * math.pi / 30
    for D, mp, Jadv in ((0.0762, 0.0012, 0.55), (0.1016, 0.0020, 0.70), (0.127, 0.0035, 0.80)):
        n = V / (Jadv * D); w = 2 * math.pi * n
        Ip = mp * D * D / 12 + 1.2e-6            # propeller as a rod + motor bell (assumed)
        tipM = math.hypot(math.pi * n * D, V) / 340.3
        print(f"{m} kg: thruster {F:.2f} N at {V:.1f} m/s; {D*1e3/25.4:.0f} in prop at J {Jadv}: {n*60:6.0f} rpm, helical tip Mach {tipM:.2f}, gyroscopic couple {Ip*w*Om:.2f} N m about the blade span")
# leg-mode torque at the leg exit joint on the mockup now on disk
r_exit = R * math.sin(math.radians(54)); foot = 0.1949
for m in (2.5, 2.84):
    for n in (4, 3):
        print(f"leg mode {m} kg on {n} feet: {m*G/n*(foot-r_exit):.2f} N m at the leg exit joint (lever {1e3*(foot-r_exit):.0f} mm); STS3215 stall 2.94, quarter of stall 0.74")
# slot share with wide canted upper slots
import math as M_
A = 4 * ((0.040 + 0.003) * math.radians(48) * R + (0.5 * (0.080 + 0.080) * 5 / 6 + 0.5 * (0.080 + 0.060) / 6 + 0.003) * math.radians(72) * R)
print(f"slot share of the surface, 43 mm lower slots and 83 mm (tapering) upper slots: {A/(4*math.pi*R*R)*100:.0f} % (mockup now 19 %)")
print(f"blade plane above the floor with the ball on its bottom pole: {150-32:.0f} to {150-11:.0f} mm")
