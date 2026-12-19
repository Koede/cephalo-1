"""Cephalo-0 v2 options sweep: flight attitude control and ball-mode rolling.
Hand-level numbers only. Tags: [repo] from rev6.1 / stage1 flight study, [guessed], [calc]."""
import math
g, rho = 9.81, 1.2
M = 5.3                      # kg [repo/brief]
W = M * g                    # N
T = 52.0                     # N total thrust in hover [repo rev6.1]
R_ball = 0.150               # m [repo]
k_gust = 0.044               # N m per m/s of draught [repo stage1 flight]
cg_err_M = 0.1               # N m CG error (brief)
gust = 2.0                   # m/s design draught [guessed]
need = cg_err_M + k_gust * gust
target = 1.5 * need          # 50 % manoeuvre margin [guessed]
print(f"W {W:.1f} N; 0.1 N m CG error = {cg_err_M/T*1000:.2f} mm offset at {T} N")
print(f"need {need:.3f} N m (0.1 + 0.044*{gust}); design target {target:.3f} N m")

# take-off topple (repo: T R theta 6.9 N m/rad vs W h theta 2.7 N m/rad)
for th_deg in (2, 3, 5):
    th = math.radians(th_deg)
    print(f"take-off topple net moment at {th_deg} deg: {(6.9-2.7)*th:.3f} N m")

# hover-time sensitivity to added mass, t ~ W^-1.5 (pack fixed)
t0 = (2.7, 3.1)  # min [repo rev6.1]
def hover(dm):
    f = (1 + dm / M) ** -1.5
    return t0[0]*f, t0[1]*f

print("\n1 moving battery")
mb = 0.44
for e in (0.030, 0.060):
    print(f"  slide +-{e*1000:.0f} mm: {mb*g*e:.3f} N m; CG shift {mb*e/M*1000:.2f} mm; swept vol ~{330*e/0.03:.0f} cm3")
print("  hover with +0.03 kg (longer slide): %.2f-%.2f min" % hover(0.03))

print("\n2 swashplate on rotor A only")
k_cyc_both = 0.88            # N m per deg cyclic [repo stage1, both rotors]
kA = k_cyc_both / 2
print(f"  {kA:.2f} N m/deg; cyclic for target {target/kA:.2f} deg; for 3 deg topple {(4.2*math.radians(3))/kA:.2f} deg")
print(f"  at +-6 deg: {kA*6:.2f} N m")
Mp = 1.42                    # N m propeller moment per blade [repo]
horn = 0.020
F_link = Mp / horn
servo_load = F_link * 2 / 3 * 0.015
print(f"  pitch link force {F_link:.0f} N (20 mm horn); servo torque ~{servo_load:.2f} N m on 15 mm arm (STS3215 stall 2.94 [repo])")
print("  hover with +0.22 kg: %.2f-%.2f min" % hover(0.22))

print("\n3 torque-modulated cyclic (Paulos-Yim) on rotor A, lag hinge at shell exit")
rpm = 1744; Om = rpm*2*math.pi/60
Rr = 0.33; e = 0.15; L = Rr - e     # m, blade span outside the exit hinge [repo-derived]
mbl = 0.375                         # kg per arm (1.5 kg / 4) [repo-derived, guessed split]
Ib = mbl*L**2/3; S = mbl*L/2
K = Om**2 * e * S
nu = math.sqrt(K/Ib)/Om
print(f"  Omega {Om:.0f} rad/s ({Om/2/math.pi:.1f} Hz 1P); lag freq nu = {nu:.2f}/rev (near 1P resonance)")
theta_c = target/kA                 # deg cyclic needed
zeta = math.radians(theta_c)/math.tan(math.radians(45))  # 45 deg lag-pitch coupling [guessed]
alpha = zeta*(K - Ib*Om**2)/(Ib + e*S)
I_hub, I_rot = 0.005, 0.0465        # kg m2 [guessed cap only] / [repo rotor A]
print(f"  lag amplitude {math.degrees(zeta):.2f} deg needs hub alpha {alpha:.0f} rad/s2")
print(f"  1P torque amplitude {I_hub*alpha:.2f} (hub only) to {I_rot*alpha:.2f} N m (whole rotor); mean 2.74, peak {2.74+I_rot*alpha:.2f} vs 3.6 limit [repo]")
for dnu in (0.95, 1.05, 1.2):
    Kd = (dnu*Om)**2*Ib
    print(f"   if nu={dnu}: alpha {zeta*abs(Kd-Ib*Om**2)/(Ib+e*S):.0f} rad/s2")

print("\n4 control vanes in the downwash (fixed tail through the cap pole)")
vi = 5.6                    # m/s mean induced [repo]
v = 2*vi; q = 0.5*rho*v**2
CL = 0.8                    # flat plate near stall [guessed]
arm = 0.19                  # m, vane 0.25 m below centre to CG 0.058 below [guessed/repo]
F = target/arm
S_v = F/2/(q*CL)
print(f"  wake {v:.1f} m/s, q {q:.0f} Pa; force per axis {F:.2f} N; area per vane {S_v*1e4:.0f} cm2, 4 vanes {4*S_v*1e4:.0f} cm2")
print("  hover with +0.20 kg and 2 pct thrust loss: %.2f-%.2f min" % tuple(x/1.02**1.5 for x in hover(0.20)))

print("\n5 inner chassis on a 2-axis gimbal under the mast (weight-shift coax)")
for mc, Lc in ((1.2, 0.10), (2.0, 0.08)):
    for d in (10, 15):
        mom = T*mc/M*Lc*math.sin(math.radians(d))
        print(f"  chassis {mc} kg at L {Lc*1000:.0f} mm, tilt {d} deg: {mom:.3f} N m; sweep {Lc*math.sin(math.radians(d))*1000:.0f} mm; servo hold {mc*g*Lc*math.sin(math.radians(d)):.2f} N m")
print("  per deg (1.2 kg, 100 mm): %.4f N m/deg" % (T*1.2/M*0.10*math.radians(1)))

print("\n6 auxiliary 3 in reversible fans in the upper dome, horizontal axis")
d = 0.0762; A = math.pi*d**2/4; FM = 0.45   # [guessed FM]
h = 0.12 + 0.058                            # m above CG
Ff = target/h
P = Ff**1.5/math.sqrt(2*rho*A)/FM
Ft = cg_err_M/h
Pt = Ft**1.5/math.sqrt(2*rho*A)/FM
print(f"  lever {h:.3f} m; full {Ff:.2f} N per fan -> {P:.0f} W; steady trim {Ft:.2f} N -> {Pt:.1f} W")
print("  hover with +0.13 kg and +10 W trim on 1240 W (60 Wh / 2.9 min): %.2f-%.2f min" % tuple(x/(1+10/1240) for x in hover(0.13)))

print("\nRolling in ball mode (internal drive limit tau = m g e)")
Crr = 0.01  # [repo lift study: 0.078 N m rolling resistance]
for name, me in (("slide +-30", 0.44*0.03), ("slide +-60", 0.44*0.06), ("chassis 1.2 kg x 26 mm", 1.2*0.026),
                 ("slide60 + chassis", 0.44*0.06+1.2*0.026), ("dedicated 1.0 kg bob e 90 mm", 0.09)):
    s = math.degrees(math.asin(me/(M*R_ball))) - math.degrees(Crr)
    print(f"  {name}: {me*g:.3f} N m, slope {s:.1f} deg net of rolling resistance")
for vb in (0.5, 1.0):
    print(f"  {vb} m/s needs shell {vb/R_ball/(2*math.pi)*60:.0f} rpm relative to the body")
a_tol = 0.44*0.06/M*math.tan(math.radians(26.2))
print(f"  side-roll lean limit 26.2 deg (band B top seam polar 63.8 [repo]): axial CG must be within {a_tol*1000:.1f} mm of centre")
print(f"  design CG 58 mm below centre [repo] gives tip-back moment {W*0.058:.2f} N m on its side")
