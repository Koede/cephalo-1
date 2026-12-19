"""R3a calc 1: hinge load path, near/far pad rows (before/after fix), bearing and pin loads, fingertip cap.
Frame: x along finger from MCP axis, y toward thumb, z up. mm, N, N*m. Tags in comments: (calc) (looked up) (guess)."""
import numpy as np
T_run = 0.157          # N*m at 1.1 A cap (calc, handexo_checks.py: kt 0.157 N*m/A x (1.1-0.1) A)
T_stall = 0.235        # N*m, Pololu 997 extrapolated stall (looked up: bom_verified.md S1 https://www.pololu.com/product/997)
# ---- hinge geometry (this spec). y stack: arm hub 12.8..16.6, gap 0.4, boss 17.0..23.0, bearings 18.0..23.0
y_arm_load = 0.5 * (14.7 + 16.6)          # shank contact length of the arm (screw head recess 12.8..14.7 does not bear) (calc)
y_b1 = 18.0 + 1.25; y_b2 = 20.5 + 1.25     # centres of the two MR63ZZ (2.5 wide each) (calc)
print("hinge force line y_h = %.2f mm" % y_arm_load)
for name, T in (("run 1.1 A", T_run), ("stall", T_stall)):
    F = T / (y_arm_load / 1000)
    # pin as beam: arm load F at y_arm_load, reactions at the two bearing centres
    RB = F * (y_b1 - y_arm_load) / (y_b2 - y_b1)      # outer bearing (opposite sign)
    RA = F + RB
    M = F * (y_b1 - y_arm_load)                      # N*mm bending in the pin between arm and bearing A
    d_root = 2.39                                   # M3 minor dia (calc 3 - 1.2269*0.5 = 2.39)
    sig = M / (np.pi * d_root**3 / 32)
    tau = F / (np.pi * d_root**2 / 4)
    print(f"[{name}] T={T:.3f} Nm  F_hinge={F:.1f} N  bearing A={RA:.1f} N  bearing B={RB:.1f} N  pin bending={sig:.0f} MPa  pin shear={tau:.1f} MPa  (A2-70 yield 450 MPa, guess: recalled ISO 3506-1)")
# ---- pad rows: equilibrium  F_h + Fn + Ff = 0 ;  y_h F_h + yn Fn + yf Ff = 0
def pads(yh, n_rng, f_rng, xs_len, label):
    F_h = T_run / (yh / 1000)
    yn = 0.5 * sum(n_rng); yf = 0.5 * sum(f_rng)
    Fn = -F_h * (yh - yf) / (yn - yf)
    Ff = -F_h - Fn
    A = 2 * xs_len * (n_rng[1] - n_rng[0])
    print(f"{label}: F_h={F_h:.2f} N  near row {abs(Fn):.2f} N over {A:.0f} mm2 = {abs(Fn)/A*1000:.2f} kPa  far row {Ff:+.2f} N (tension -> palm strap)")
    return abs(Fn) / A * 1000, Ff
print("--- pad check, first CAD lever 13.7 mm, near row y -8..13, 2 x 36 mm")
pads(13.7, (-8, 13), (-63, -39), 36.0, "first CAD")
print("--- same hinge lever as the new hinge (15.65), old pads")
pads(y_arm_load, (-8, 13), (-63, -39), 36.0, "new hinge, old pads")
print("--- FIX: near row widened to y -14..15, length 40 (x -94..-54 and -45..-5), far row unchanged")
p_new, Ff = pads(y_arm_load, (-14, 15), (-63, -39), 40.0, "new hinge, new pads")
for lim, tag in ((8.0, "project continuous limit 8 kPa (guess, no source)"), (4.27, "capillary closing 32 mmHg (looked up: bom_verified.md S28 https://mdpi.com/2313-7673/10/8/519)")):
    print(f"   margin vs {tag}: {lim/p_new:.2f}x")
print("   stall torque case:", end=" "); 
F_h = T_stall / (y_arm_load / 1000); Fn = F_h * (y_arm_load + 51) / (0.5 + 51); print(f"near row {Fn:.1f} N -> {Fn/2320*1000:.2f} kPa (burst, 16 kPa guess limit)")
print(f"   strap tension for the far row: {abs(Ff):.2f} N at 1.1 A ; strap slots 2 x (30 x 2.5) at plate ulnar edge")

# ---- fingertip cap. hand: hw=7.5, hz=7.0, tip dome centre x = 94 - 7.5 (HAND in handexo_cad.py)
hw, hz, FT = 7.5, 7.0, 94.0
xc = FT - hw
A_full = np.pi * hw * hz
print("\n--- fingertip push, 30 N")
print(f"fingertip full cross-section (equator x={xc:.1f}) = {A_full:.1f} mm2")
def proj(xr):
    """projected area of the dome part ahead of a cap rim at x = xr (ellipsoid, semi-axes hw, hz, hw along x)"""
    u = np.clip((xr - xc) / hw, -1, 1)
    return A_full * (1 - u**2) if u > 0 else A_full
for xr in (90.0, 88.0, 86.5):
    a = proj(xr)
    print(f" cap rim at x={xr:5.1f}: ideal conformal projected area {a:6.1f} mm2 -> {30/a*1000:6.1f} kPa at 30 N, {67/a*1000:6.1f} kPa at 67 N")
print(" first CAD: measured unloaded patch 148 mm2 -> %.0f kPa (rim at x=90, 0.3 mm off the skin)" % (30 / 148 * 1000))
# friction sleeve behind the equator: TPU 95A, 10 mm long, 0.3 mm radial pre-squeeze
per = 2 * np.pi * np.sqrt((hw**2 + hz**2) / 2)
L_s = 10.0; p_s = 8.0e-3     # MPa, sleeve contact pressure held at the continuous limit (guess)
N = per * L_s * p_s; mu = 0.5   # (guess) TPU on dry skin
F_s = mu * N
print(f" sleeve: perimeter {per:.1f} mm x {L_s:.0f} mm = {per*L_s:.0f} mm2, normal {N:.2f} N, friction share at mu {mu} = {F_s:.2f} N")
Fp = 30 - F_s
print(f" cap {A_full:.0f} mm2 + sleeve: {Fp:.2f} N / {A_full:.1f} = {Fp/A_full*1000:.1f} kPa (limit 200)  margin {200/(Fp/A_full*1000):.2f}x ; without sleeve credit {30/A_full*1000:.1f} kPa")
print(f" peak/mean factor for a real pulp (guess) 1.3 -> {1.3*Fp/A_full*1000:.0f} kPa : above the 188 kPa discomfort value, so the spec also caps the push at 25 N")
print(f" push that gives 150 kPa on the cap: {150e-3*A_full:.1f} N ; 120 kPa: {120e-3*A_full:.1f} N (the 250 mm2 'contoured' value in refine/C2.md cannot be reached: the fingertip section is {A_full:.0f} mm2)")
