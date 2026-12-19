"""R3a calc 3: axial length budget of the motor -> coupler -> hex tube -> sliding hex rod chain, torque and thrust checks.
mm, N, N*m. The sliding member is hex 4.00 AF rod sliding in the K&S 3/16 in hex tube (AF 4.04 inside, from bom_verified.md S12)."""
import numpy as np
stroke, tip_stow = 27.2, 85.0
p = 5.0          # bit protrusion in front of the holder face (guess; CAD had 2.8)
holder = 7.0     # bit holder length (guess)
shoulder = 1.0
for lab, bearing in (("thrust ball bearing F3-8M style 3.5 thick (guess: size not verified)", 3.5), ("PTFE thrust washer pair 1.0 thick", 1.0)):
    f = shoulder + bearing + holder
    for e in (6.0, 8.0):               # hex still inside the tube at full extension
        x_mouth = tip_stow - p - f
        L_hex = stroke + e
        hex_rear = x_mouth - L_hex      # stowed
        gap = 0.7
        sleeve = 8.0                     # coupler sleeve inside the tube; motor shaft goes into it
        tube_start = hex_rear - gap - sleeve
        motor_rear = tube_start - 25.5   # motor body 25.5 long ends at tube start (gearbox face), bom_verified.md S1
        x0 = motor_rear - 2.0            # 2 mm shell wall
        print(f"{lab}; engagement {e} mm: mouth x={x_mouth:.1f}, hex rod {L_hex:.1f} long (x {hex_rear:.1f}..{x_mouth:.1f}), tube starts {tube_start:.1f}, motor rear {motor_rear:.1f}, module rear x0 = {x0:.1f}")
print("rear limit from the hinge/plate: module rear must stay >= about 0 (plate ends x -5 and the lockout servo at x<=-6 sweep in at hyperextension)")
# tip play from hex clearance
e = 6.0; clr = 4.04 - 4.00
ang = clr / e    # rad, rod tilts in the tube over its engagement (calc, flat-to-flat 0.04 mm)
over = stroke + p + 1.0 + 3.5 + 7.0 + 0.0
print(f"tip play at full extension: clearance {clr:.2f} mm over {e} mm engagement = {ang*1000:.1f} mrad x {over:.1f} mm overhang = {ang*over:.2f} mm (calc)")
# ---- coupler: D flat on 3 mm shaft
T_run, T_stall = 0.157, 0.235
r = 1.5; flat_depth = 0.5      # D flat depth 0.5 mm (guess: not verified)
chord = 2 * np.sqrt(r**2 - (r - flat_depth)**2)
L_eng = 8.0
arm_ = chord / 2
for lab, T in (("1.1 A", T_run), ("stall", T_stall)):
    F = T * 1000 / arm_          # N at the flat edge lever (conservative: force at half the chord)
    bear = F / (chord * L_eng)
    shaft_tau = T * 1000 / (np.pi * 3.0**3 / 16)
    print(f"coupler D flat [{lab}]: chord {chord:.2f} mm, force {F:.0f} N, bearing on the flat {bear:.1f} MPa (retaining-compound + brass 360 yield ~120 MPa: guess), shaft shear {shaft_tau:.0f} MPa")
# hex spigot / tube
af = 4.04; wall = 0.36; af_o = 4.76
A_enc = 0.866 * ((af + af_o) / 2) ** 2
for lab, T in (("1.1 A", T_run), ("stall", T_stall)):
    tau = T * 1000 / (2 * A_enc * wall)
    print(f"hex tube Bredt shear [{lab}]: {tau:.0f} MPa (brass tube, 100 MPa allowable guess)")
# flat bearing hex rod in tube: 6 flats, 3 loaded, lever AF/2
flat_len = 4.04 / np.sqrt(3)
for lab, T in (("1.1 A", T_run), ("stall", T_stall)):
    F = T * 1000 / (3 * 2.0)     # N per loaded flat, lever 2.0 mm
    print(f"hex flat bearing [{lab}] 6.0 mm engaged: {F/(flat_len*6.0):.1f} MPa")
# ---- thrust path
print("\nthrust path (push, rearward on the bit): bit -> holder -> shaft washer -> thrust bearing -> housing washer -> collar ledge -> collar -> peg D3 -> shuttle S -> pawl tooth -> splint -> cup -> fingertip")
print("The hex rod can never reach the coupler: S rear stop leaves a clearance of", end=" ")
hex_rear_stowed_gap = 0.7
print(f"{hex_rear_stowed_gap} mm between rod rear end and coupler sleeve end at the stowed stop (calc, 0.7 mm gap in the budget above); the motor bushing sees 0 N axial.")
for lab, F in (("30 N", 30.0), ("90 N", 90.0)):
    # PTFE washer: area pi/4 (8^2-3.5^2)  ; pv at 210 rpm no-load, r_mean 2.9
    A = np.pi / 4 * (8.0**2 - 3.5**2); pr = F / A
    v = 210 * 2 * np.pi / 60 * 2.9e-3
    drag = 0.1 * F * 2.9e-3   # mu 0.1 (guess)
    print(f" {lab}: PTFE washer pressure {pr:.2f} MPa, v {v:.3f} m/s, pv {pr*v:.3f} MPa*m/s (unfilled PTFE ~0.04 limit: guess), drag torque {drag:.4f} N*m = {drag/T_run*100:.0f}% of T_run")
    drag_b = 0.003 * F * 2.9e-3
    print(f"      ball thrust bearing drag (mu_eff 0.003 guess) {drag_b*1000:.2f} N*mm; static load rating of a 3x8x3.5 thrust bearing not verified (guess >= 1000 N class) vs {F} N")
