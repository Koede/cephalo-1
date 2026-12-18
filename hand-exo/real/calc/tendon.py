"""R3a calc 2: tendon kinematics (2:1 multiplier), friction, forces, springs, stops. mm, N, N*m."""
import numpy as np
R = 13.0                      # drum cord-centre radius: groove bottom 12.8 + 0.19 cord radius (calc)
stroke = 27.2                 # bit stroke from the CAD (stowed tip x 85, extended 112.2)
print("--- kinematics: cord change dL = R*theta; shuttle S moves 2*dL (cord from fixed anchor A round the sheave on B to S)")
for th in (0, 4.4, 8.8, 30, 55, 60, 75, 90):
    dL = R * np.radians(th); s = min(2 * dL, stroke)
    print(f" theta {th:5.1f} deg  dL {dL:5.2f} mm  S travel {2*dL:5.2f} mm  S used {s:5.2f}  over-travel cord {max(0, dL-stroke/2):4.2f} mm")
th_full = np.degrees(stroke / (2 * R)); print(f"full stroke at theta = {th_full:.2f} deg ; lost motion 4.0 mm of S = {np.degrees(4.0/(2*R)):.2f} deg of MCP")
print(f"over-travel from {th_full:.1f} to 90 deg = {R*np.radians(90-th_full):.2f} mm of cord taken by the cartridge spring")
# ---- tangent geometry for the eyelet E on the arm (arm frame fixed)  E = (19, 19) in x,z ; drum centre 0,0
E = np.array([19.0, 19.4]); dE = np.hypot(*E); al = np.degrees(np.arccos(R / dE)); phiE = np.degrees(np.arctan2(E[0], E[1]))
psiT = phiE - al
print(f"E=(19,19.4): |E|={dE:.2f}, tangent length {np.sqrt(dE**2-R**2):.2f} mm, cord leaves drum at psi={psiT:.1f} deg from +z; drum anchor placed at psi=-45 deg (arc 29 deg at theta 0)")
# turning of the cord at E: in x-z the cord arrives from T, leaves along +x; y jog from drum plane y=18.8 to lane y=14.6 over x 19..30
T0 = R * np.array([np.sin(np.radians(psiT)), np.cos(np.radians(psiT))])
# drum cord plane y=18.8, eyelet hole y=18.1, B bore axis y=18.1 (straight run along x)
v1 = np.array([E[0] - T0[0], 18.1 - 18.8, E[1] - T0[1]])
v2 = np.array([11.0, 0.0, 0.0])
ang = np.arccos(np.dot(v1, v2) / np.linalg.norm(v1) / np.linalg.norm(v2))
print(f"turn angle at E guide hole = {np.degrees(ang):.1f} deg = {ang:.2f} rad")
print("--- capstan factor e^(mu*phi) at E (the only sliding bend; the drum arc rolls, the sheave is a bearing)")
for mu, tag in ((0.05, "UHMWPE on PTFE (guess)"), (0.085, "Dyneema on aluminium drum (looked up: Practical Sailor tech guide via search summary, https://www.practical-sailor.com/?p=818467)"), (0.15, "printed PETG hole (guess)"), (0.25, "dirty/worn (guess)")):
    print(f"  mu {mu:5.3f}: factor {np.exp(mu*ang):.3f}   {tag}")
# ---- return spring on S (tension-free compression spring over a 2 mm rod) and forces
k = 0.06; F_ext = 1.5; F_stow = F_ext + k * stroke
print(f"\n--- return spring on S: F at extended {F_ext} N (guess: drag 0.3 + 5x margin for hex-tube drag), rate {k} N/mm (guess) -> F stowed {F_stow:.2f} N")
d = 0.30; Dm = 2.70; G = 69000.0   # wire dia, mean coil dia, shear modulus MPa (302 SS ~ 69 GPa, guess)
Na = G * d**4 / (8 * Dm**3 * k); Nt = Na + 2; solid = Nt * d
L_stow = 19.5; L_ext = L_stow + stroke; L0 = L_ext + F_ext / k
C = Dm / d; Kw = (4*C-1)/(4*C-4) + 0.615/C
tau = Kw * 8 * F_stow * Dm / (np.pi * d**3)
print(f" wire {d} mm, mean dia {Dm}, active coils {Na:.1f}, solid height {solid:.1f} mm, working length stowed {L_stow} / extended {L_ext:.1f}, free length {L0:.1f} mm, stress {tau:.0f} MPa (music wire ~1900 MPa tensile: guess)")
print(" NOTE: stowed length 19.5 is only %.1f mm above solid -> use d=0.30 with the rear seat at x 25.5 as drawn, no spare" % (L_stow - solid))
# cord tension and MCP moment
for lab, F_S in (("extended", F_ext), ("stowed (theta>=%.0f)" % th_full, F_stow)):
    T1 = 2 * F_S * np.exp(0.085 * ang)          # at the drum side while retracting (friction adds)
    print(f" retract at {lab}: S force {F_S:.2f} N -> cord tension at B 2F = {2*F_S:.2f} N, at drum with mu 0.085: {T1:.2f} N, MCP moment {T1*R:.1f} N*mm")
k_o = 1.0; pre = 7.0
peak = pre + k_o * R * np.radians(90 - th_full)
print(f"over-travel cartridge: preload {pre} N (> 2*F_stow*e^(mu phi) = {2*F_stow*np.exp(0.15*ang):.2f} N), rate {k_o} N/mm, peak at 90 deg {peak:.2f} N -> MCP moment {peak*R:.0f} N*mm ({peak*R/1000/0.96*100:.0f} % of the ~0.96 N*m capacity quoted in refine/C2.md)")
print(f"extension moment authority: spring-only extension needs F_S>{F_ext} N; tendon moment at full retract {2*F_stow*R:.0f} N*mm")
# ---- extension: can the spring pull the cord back through E ?  tension at drum side must stay > 0
for mu in (0.085, 0.25):
    Tb = 2 * F_ext - 2 * 0.3          # at B: 2F minus B-lane drag 2*0.3 N (guess)
    Td = Tb / np.exp(mu * ang)
    print(f" extend, mu {mu}: tension B {Tb:.2f} N -> drum side {Td:.2f} N (>0 means cord stays taut)")
# ---- stops, pawl, peg: bearing stresses (printed PETG) at 30 N working and 90 N overload
print("\n--- stops / pawl / peg (N and mm)")
for lab, F in (("30 N", 30.0), ("90 N", 90.0)):
    pawl = F / (2.4 * 4.0)           # pawl tooth face 2.4 high x 4.0 wide on the notch in S
    stopf = F / (4.0 * 3.5)          # front stop: S front face area 4.0 x 3.5 (not used for push; push goes to the pawl)
    peg = F / (3.0 * 4.0)            # peg D3 in a 4.0 deep pocket
    print(f" {lab}: pawl face {pawl:.1f} MPa (2.4x4.0), peg pocket {peg:.1f} MPa (3.0 x 4.0), allowable bearing 15 MPa (guess)")

# ---- over-travel cartridge spring (in B): rate 1.0 N/mm, preload 8 N
d2, D2, k2 = 0.45, 2.70, 1.0
N2 = G * d2**4 / (8 * D2**3 * k2); solid2 = (N2 + 2) * d2
work = pre / k2 + R * np.radians(90 - th_full)
Lfree = solid2 + 0.5 + work + 0.5
C2 = D2 / d2; Kw2 = (4*C2-1)/(4*C2-4) + 0.615/C2
tau2 = Kw2 * 8 * (pre + k2 * R*np.radians(90-th_full)) * D2 / (np.pi * d2**3)
print(f"\n--- cartridge spring (guess: custom, wire {d2}, mean dia {D2}): active coils {N2:.1f}, solid {solid2:.1f} mm, compressed length at preload {Lfree-pre/k2:.1f}, free length {Lfree:.1f} mm, shear stress at 90 deg {tau2:.0f} MPa")
print(f"B body length 30.0: bore 26.0 holds spring + piston 3.0 + front/rear walls")
print(f"B travel = stroke/2 = {stroke/2:.1f} mm; sheave P0 = 60.0, P extended = {60.0+stroke/2:.1f}; A post x=82; S lug 20 mm ahead of S rear (x 65 stowed); check L2: stowed {(82-60)+(65-60):.1f} extended {(82-(60+stroke/2))+((65+stroke)-(60+stroke/2)):.1f}")
