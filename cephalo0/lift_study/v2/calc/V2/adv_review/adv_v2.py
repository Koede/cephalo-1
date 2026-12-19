#!/usr/bin/env python3
"""Adversarial review of V2 refined. Own arithmetic. Inputs [repo] = refine_out.txt / refine.py values."""
import math, json, os
G, RHO, RS = 9.81, 1.2, 0.150
out = []
def P(s): out.append(s); print(s)

# ---- 1. A/B blade vertical clearance (refine geometry: hinges at polar 54 / 66, flight hip pitch 0)
zA = -RS*math.cos(math.radians(54)); zB = -RS*math.cos(math.radians(66))
dz = zB - zA
P(f"1 plane spacing from refine geometry: zA {zA*1e3:.1f} zB {zB*1e3:.1f} -> {dz*1e3:.1f} mm [calc, polars repo]")
for name, c, t in (("seg1 78x28", 0.078, 0.028), ("distal 65x15.5", 0.065, 0.0155)):
    for th in (-3.9, 0.0, 16.0, 20.1):
        h = c*abs(math.sin(math.radians(th))) + t*math.cos(math.radians(th))
        P(f"  {name} pitch {th:5.1f}: blade envelope height {h*1e3:.1f} mm; need dz >= {h*1e3:.1f} (A top + B bottom = one envelope) -> gap at 27 mm {(dz-h)*1e3:+.1f}, at repo baseline 57 mm {(0.057-h)*1e3:+.1f} [calc]")
P("  radial overlap: A seg1 r 136-202, B seg1 r 152-218 -> seg1 vs seg1 at r 152-202 [repo refine_out]")

# ---- 2. inflow-gradient (wake skew) pitch moment, rigid rotors, 3 m/s edgewise
T_rot = 29.8; R = 0.362; r0 = 0.136; c = 0.0688; om = 1866*2*math.pi/60
A = math.pi*R**2; vi = math.sqrt(T_rot/(2*RHO*A))
for V in (1.0, 2.0, 3.0):
    chi = math.atan(V/vi); kx = math.tan(chi/2)   # Coleman [textbook, recall]
    for a in (2.07, math.pi):                      # refine fitted slope; half of 2 pi
        M1 = 2*0.5*0.5*RHO*om*c*a*kx*vi/R*(R**4-r0**4)/4
        P(f"2 gust {V} m/s: vi {vi:.2f}, chi {math.degrees(chi):.0f} deg, kx {kx:.2f}, a {a:.2f}/rad: pitch moment {M1:.3f} N m per rotor, both rotors same sign {2*M1:.3f} N m vs gimbal 0.305 - CG 0.10 = 0.205 [calc]")

# ---- 3. natural coning and moments at the root, CF offset at knuckles
segsA = [(0.136, 0.202, 0.1162, 0.014), (0.202, 0.242, 0.053, 0.00775), (0.242, 0.282, 0.050, 0.00775), (0.282, 0.322, 0.050, 0.00775), (0.322, 0.362, 0.022, 0.00775)]
w2 = om**2
Ifl = sum(m*(((a+b)/2)-0.136)**2 + m*(b-a)**2/12 for a, b, m, y in segsA)   # about root pin
Sfl = sum(m*((a+b)/2)*(((a+b)/2)-0.136) for a, b, m, y in segsA)
M_lift = 2.12
k_cf = w2*Sfl      # restoring N m/rad (hinge offset included: m w^2 r (r-e))
beta0 = M_lift/k_cf
P(f"3 flap: CF stiffness about the root pin {k_cf:.0f} N m/rad; lift moment 2.12 [repo] -> natural coning {math.degrees(beta0):.2f} deg [calc]")
for b in (5.0,):
    P(f"  geometric coning {b} deg held rigid: net down-moment on the root lock {k_cf*math.radians(b)-M_lift:.1f} N m (refine counts 2.1 up) [calc]")
# knuckle CF-offset moment: pins 5 mm under outer face, distal centroid at 7.75 mm -> 2.75 mm offset
for i, (a, b, m, y) in enumerate(segsA[1:], start=2):
    Fout = sum(mm*w2*(aa+bb)/2 for aa, bb, mm, yy in segsA[i-1:])
    M = Fout*0.00275
    P(f"  K{i}: CF outboard {Fout:.0f} N x 2.75 mm offset = {M:.2f} N m anti-curl into the printed back stop; stop force at 3 mm lever {M/0.003:.0f} N [calc, offset from refine dims]")

# ---- 4. band B ring: 2 opposite outward point loads
F = 2683; Rb = 0.137
Mring = F*Rb/math.pi
for allow in (15e6, 20e6):
    Z = Mring/allow; t = math.sqrt(6*Z/0.060)
    P(f"4 band B as a free ring, 2 x {F} N opposite: M = F R/pi = {Mring:.0f} N m; PETG at {allow/1e6:.0f} MPa needs Z {Z*1e9:.0f} mm3 = a 60 mm tall band {t*1e3:.0f} mm thick [calc, Roark ring case recall]; so a diametral tie through the hub is mandatory and is not in the mass budget")

# ---- 5. motor heat (adiabatic)
P_sh = 689/0.96
for eta_m in (0.85, 0.88):
    loss = P_sh*(1/eta_m-1)
    for tt in (150, 2*150):
        dT = loss*tt/(0.161*460)
        P(f"5 MN6007II: shaft {P_sh:.0f} W, motor eta {eta_m} [guessed] -> loss {loss:.0f} W; {tt} s adiabatic on 161 g (c 460 J/kg K, recall) -> +{dT:.0f} K [calc]")
P(f"  max T/W from torque limit: 4.13/3.53 = {4.13/3.53:.2f} (thrust ~ Q at fixed Cl) [calc]")

# ---- 6. rotor pack g at a realistic radius (68T HTD3M pulley pitch r = 68*3/2/pi)
rp = 68*3/(2*math.pi)/1000
for r in (0.025, rp+0.010, 0.060):
    P(f"6 rotor B at 1873 rpm, r {r*1e3:.0f} mm: {(1873*2*math.pi/60)**2*r/G:.0f} g (68T pulley pitch r {rp*1e3:.1f} mm) [calc]")

# ---- 7. drag sensitivity: Cd_ref at which Q hits the limit, base drag estimate
# refine: FM 0.33 -> Cd scale (1/0.33-1.15)/(1/0.40-1.15) gives Q ratio 1.02
s33 = (1/0.33-1.15)/(1/0.40-1.15)
P(f"7 refine FM 0.33 case = Cd_ref x {s33:.2f} = {0.1204*s33:.3f} -> Q 1.02 of limit [repo refine_out]")
for name, t, c in (("seg1", 28, 78), ("distal", 15.5, 65)):
    for cpb in (0.4, 0.6):
        P(f"  blunt base drag {name}: -Cpb {cpb} [guessed textbook range] x t/c {t/c:.2f} = Cd_base {cpb*t/c:.3f} (before friction, LE separation, knuckle gaps) vs Cd at hover in refine {0.1204*(0.65+0.35*(0.65/0.538)**2):.3f} [calc]")

# ---- 8. toggle crank throw for K2/K3 (rocker 8 mm, swing 15.3 deg between the two dead centres)
for sw in (15.3,):
    a = 0.008*math.sin(math.radians(sw/2))
    P(f"8 crank-rocker with dead centres at 0 and {sw} deg on an 8 mm rocker: crank throw ~ {a*1e3:.2f} mm; 0.2 mm printed play = {math.degrees(0.0002/0.008):.1f} deg at the knuckle; coupler 132 N lands on the micro-servo output as radial load [calc]")

# ---- 9. STS3032 fit in seg 2 (40 mm pitch, reliefs 20 mm at K1 side, 8 mm at K2 side)
full = 40 - 20 - 8
P(f"9 seg 2 full-thickness length {full} mm vs STS3032 body 23.2 mm + walls [calc, search-summary dims]; 32T GT2 knee pulley OD ~{32*2/math.pi+1.4:.1f} mm on a pin 7 mm under the outer face pokes {(32*2/math.pi+1.4)/2-7:.1f} mm out of the outer face [calc]")

# ---- 10. landing tip-over and release energy
M = 6.067; h = 0.093; rf = 0.025
dh = math.hypot(h, rf) - h
P(f"10 foot tip-over energy {M*G*dh:.2f} J; lateral drift giving that KE {math.sqrt(2*G*dh):.2f} m/s (at full weight on the foot) [calc]")
r_cg = sum(m*(a+b)/2 for a, b, m, y in segsA)/sum(m for a, b, m, y in segsA)
m_arm = 0.525 - 0.234
v = om*r_cg
P(f"  released arm (outboard of root, {m_arm*1e3:.0f} g) at CG r {r_cg*1e3:.0f} mm: {v:.0f} m/s, {0.5*m_arm*v**2:.0f} J [calc]")
P(f"  hip pitch flight hold if no separate toggle actuator: 2.1 N m/2.5/0.95 = {2.1/2.5/0.95:.2f} N m = {2.1/2.5/0.95/0.98:.2f} x rated [calc]")
# feather hold at hover pitch 20.1 instead of 14 deg
f = math.sin(2*math.radians(20.1))/math.sin(2*math.radians(14))
P(f"11 propeller moment at 20.1 deg vs 14 deg: x{f:.2f} -> {0.98*f:.2f} N m, servo {(0.98*f+0.15)/3/0.9:.2f} N m [calc]")
json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "adv_v2_out.json"), "w"), indent=1)
open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "adv_v2_out.txt"), "w").write("\n".join(out)+"\n")
